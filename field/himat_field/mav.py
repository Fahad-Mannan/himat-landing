"""pymavlink link for the field app (no ROS, no MAVROS). Frames converted exactly as MAVROS does (frames.py).

  link = MavLink("udpin:0.0.0.0:14550")  # SITL test;  on the Pi "/dev/ttyAMA0,115200" (TELEM2, measured 2026-11-29)
  link.start(); link.wait_ready()
  link.set_mode("GUIDED"); link.arm(); link.takeoff(4.0)
  link.send_vel_yaw(vel_enu, yaw_enu)                # SET_POSITION_TARGET_LOCAL_NED, velocity + yaw
Pose (LOCAL_POSITION_NED + ATTITUDE) is published to callbacks in ENU / FLU on the app clock time.monotonic()
(receipt time, like the ROS localizer's 'receipt' time base). REAL DRONE: requires Fahad's approval and the
parameter backup (the project notes file); the app does not change parameters.

Target: the vehicle's system / component ids are taken from its first HEARTBEAT (autopilot != INVALID, type not GCS);
nothing is ever sent before that, and 1 is never assumed (the field drone is SYSID_THISMAV 13). Messages from other
systems (GCS 255, ...) are ignored. Own ids: source system 245, component 191 (MAV_COMP_ID_ONBOARD_COMPUTER), distinct
from the GCS (SYSID_MYGCS 255) and the vehicle.
"""
from __future__ import annotations

import math
import threading
import time

import numpy as np

from . import frames as F

COPTER_MODES = {"STABILIZE": 0, "ALT_HOLD": 2, "AUTO": 3, "GUIDED": 4, "LOITER": 5, "RTL": 6, "LAND": 9}
SOURCE_SYSTEM, SOURCE_COMPONENT = 245, 191
MAV_CMD_SET_MESSAGE_INTERVAL = 511
MSG_IDS = {"LOCAL_POSITION_NED": 32, "ATTITUDE": 30, "GLOBAL_POSITION_INT": 33}
MAV_CMD_SET_EKF_SOURCE_SET = 42007


class MavLink:
    def __init__(self, url: str, source_system=SOURCE_SYSTEM, source_component=SOURCE_COMPONENT):
        from pymavlink import mavutil
        if source_system == 255:
            raise ValueError("source system 255 is the GCS (SYSID_MYGCS); use a companion id")
        self.mavutil = mavutil
        self.source = (source_system, source_component)
        self.target = None                 # (system, component) of the vehicle, from its first HEARTBEAT
        self.rx_count = {}
        self.rx_first, self.rx_last = {}, {}
        self.m = mavutil.mavlink_connection(url, source_system=source_system, source_component=source_component,
                                            dialect="ardupilotmega", autoreconnect=True)
        self.lock = threading.Lock()
        self.pos_ned = None
        self.att = None                    # (roll, pitch, yaw) NED/FRD
        self.mode = None
        self.armed = False
        self.gps = None                    # (lat, lon) from GLOBAL_POSITION_INT
        self.pose_cbs = []
        self.acks = {}
        self.statustext = []
        self._stop = threading.Event()
        self.t0 = time.monotonic()

    # ------------------------------------------------------------ rx
    def start(self):
        self.th = threading.Thread(target=self._rx, daemon=True)
        self.th.start()

    def _rx(self):
        while not self._stop.is_set():
            msg = self.m.recv_match(blocking=True, timeout=0.5)
            if msg is None:
                continue
            t = time.monotonic()
            ty = msg.get_type()
            src = (msg.get_srcSystem(), msg.get_srcComponent())
            if ty == "BAD_DATA":
                continue
            if self.target is None and ty == "HEARTBEAT" and self._is_vehicle_heartbeat(msg):
                if src[0] == self.source[0]:
                    raise RuntimeError(f"vehicle system id {src[0]} equals our source system id")
                self.target = src
                self.statustext.append((t, f"target vehicle sys {src[0]} comp {src[1]}"))
            if self.target is None or src[0] != self.target[0]:
                continue                                         # other systems (GCS, ...) or before the target
            self.rx_count[ty] = self.rx_count.get(ty, 0) + 1
            self.rx_first.setdefault(ty, t)
            self.rx_last[ty] = t
            if ty == "HEARTBEAT" and src == self.target:
                self.armed = bool(msg.base_mode & 128)
                self.mode = self.mavutil.mode_string_v10(msg)
            elif ty == "LOCAL_POSITION_NED":
                self.pos_ned = np.array([msg.x, msg.y, msg.z])
                self._emit(t)
            elif ty == "ATTITUDE":
                self.att = (msg.roll, msg.pitch, msg.yaw)
                self._emit(t)
            elif ty == "GLOBAL_POSITION_INT":
                self.gps = (msg.lat * 1e-7, msg.lon * 1e-7)
            elif ty == "COMMAND_ACK":
                self.acks[msg.command] = (msg.result, t)
            elif ty == "STATUSTEXT":
                self.statustext.append((t, msg.text))

    def _is_vehicle_heartbeat(self, msg):
        m = self.mavutil.mavlink
        return msg.autopilot != m.MAV_AUTOPILOT_INVALID and msg.type not in (m.MAV_TYPE_GCS, m.MAV_TYPE_ONBOARD_CONTROLLER)

    def _emit(self, t):
        if self.pos_ned is None or self.att is None:
            return
        p_enu, q = self.pose_enu()
        for cb in self.pose_cbs:
            cb(t, p_enu, q)

    def pose_enu(self):
        p = F.ned_to_enu(self.pos_ned)
        R = F.att_ned_frd_to_enu_flu(F.R_from_euler_ned(*self.att))
        return p, F.R_to_quat_xyzw(R)

    def wait_ready(self, timeout=60.0):
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            if self.target is not None and self.pos_ned is not None and self.att is not None and self.mode is not None:
                return True
            time.sleep(0.1)
        return False

    def wait_target(self, timeout=60.0):
        t_end = time.monotonic() + timeout
        while self.target is None and time.monotonic() < t_end:
            time.sleep(0.05)
        return self.target is not None

    def request_streams(self, hz_pos=25, hz_att=25, hz_gps=2):
        """MAV_CMD_SET_MESSAGE_INTERVAL for this link only (not a parameter; lasts until reboot). Fallback when the
        SRx stream rates of the port are not set. 25 Hz pose + attitude fit 115200 baud with margin."""
        for name, hz in (("LOCAL_POSITION_NED", hz_pos), ("ATTITUDE", hz_att), ("GLOBAL_POSITION_INT", hz_gps)):
            self.command_long(MAV_CMD_SET_MESSAGE_INTERVAL, MSG_IDS[name], int(1e6 / hz))

    # ------------------------------------------------------------ tx
    def _tgt(self):
        if self.target is None:
            raise RuntimeError("no vehicle heartbeat yet: refusing to send")
        return self.target

    def command_long(self, cmd, p1=0, p2=0, p3=0, p4=0, p5=0, p6=0, p7=0):
        ts, tc = self._tgt()
        with self.lock:
            self.m.mav.command_long_send(ts, tc, cmd, 0, p1, p2, p3, p4, p5, p6, p7)

    def wait_ack(self, cmd, after_t, timeout=3.0):
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            a = self.acks.get(cmd)
            if a and a[1] >= after_t:
                return a[0] == 0
            time.sleep(0.02)
        return False

    def set_mode(self, name):
        with self.lock:
            self.m.mav.set_mode_send(self._tgt()[0], 1, COPTER_MODES[name])   # CUSTOM_MODE_ENABLED

    def arm(self):
        t = time.monotonic()
        self.command_long(400, 1)                                   # MAV_CMD_COMPONENT_ARM_DISARM
        return self.wait_ack(400, t)

    def takeoff(self, h):
        t = time.monotonic()
        self.command_long(22, 0, 0, 0, float("nan"), 0, 0, float(h))   # MAV_CMD_NAV_TAKEOFF
        return self.wait_ack(22, t)

    def set_ekf_source_set(self, n):
        t = time.monotonic()
        self.command_long(MAV_CMD_SET_EKF_SOURCE_SET, n)
        return self.wait_ack(MAV_CMD_SET_EKF_SOURCE_SET, t)

    def send_vel_yaw(self, vel_enu, yaw_enu):
        v = F.enu_to_ned(vel_enu)
        tb = int((time.monotonic() - self.t0) * 1000) & 0xFFFFFFFF
        ts, tc = self._tgt()
        with self.lock:
            self.m.mav.set_position_target_local_ned_send(tb, ts, tc,
                                                          1, F.MASK_VEL_YAW, 0, 0, 0, float(v[0]), float(v[1]),
                                                          float(v[2]), 0, 0, 0, float(F.yaw_enu_to_ned(yaw_enu)), 0)

    def send_vision_position(self, t_usec, p_enu, rpy_ned=(0.0, 0.0, 0.0)):
        """GPS-free mode: VISION_POSITION_ESTIMATE in local NED (as MAVROS vision_pose sends it)."""
        n = F.enu_to_ned(p_enu)
        with self.lock:
            self.m.mav.vision_position_estimate_send(int(t_usec), float(n[0]), float(n[1]), float(n[2]),
                                                     float(rpy_ned[0]), float(rpy_ned[1]), float(rpy_ned[2]))

    def rx_rates(self, types=("LOCAL_POSITION_NED", "ATTITUDE", "GLOBAL_POSITION_INT", "HEARTBEAT")):
        """Mean received rate [Hz] per message type from the target vehicle (for the log)."""
        out = {}
        for ty in types:
            n, t0, t1 = self.rx_count.get(ty, 0), self.rx_first.get(ty), self.rx_last.get(ty)
            out[ty] = round((n - 1) / (t1 - t0), 2) if n > 1 and t1 > t0 else None
        return out

    def send_statustext(self, text, severity=6):
        """STATUSTEXT (no target; ArduPilot routes it to its other links, e.g. the 433 MHz GCS link). <= 50 chars."""
        self._tgt()                                        # only once the vehicle is known
        with self.lock:
            self.m.mav.statustext_send(int(severity), text.encode("ascii", "replace")[:50])

    def stop(self):
        self._stop.set()


def yaw_of_q(q):
    x, y, z, w = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
