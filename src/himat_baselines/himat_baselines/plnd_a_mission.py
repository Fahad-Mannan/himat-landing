"""plnd_a_mission: baseline A = GPS waypoint over the GPS-surveyed landing tag, then ArduPilot LAND
with built-in precision landing (PLND_TYPE=1, fed by plnd_bridge). No HiMAT logic.

Phases: WAIT_FCU -> ARMING -> TAKEOFF (h_app) -> WAYPOINT (setpoint_raw/global, relative altitude
h_app, yaw = take-off yaw) -> LAND (when the EKF says it is within arrive_tol of the surveyed point and
slow for arrive_hold_s, or after waypoint_timeout_s) -> DONE (disarmed).
Publishes /himat/state (vehicle position only) and /himat/events (same event names as the HiMAT
controller: phase, transition, mode_request, disarmed) so run_once metrics apply unchanged.
"""
from __future__ import annotations

import json
import math
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import GlobalPositionTarget, State
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String
from himat_msgs.msg import HimatState

MASK = (GlobalPositionTarget.IGNORE_VX | GlobalPositionTarget.IGNORE_VY | GlobalPositionTarget.IGNORE_VZ |
        GlobalPositionTarget.IGNORE_AFX | GlobalPositionTarget.IGNORE_AFY | GlobalPositionTarget.IGNORE_AFZ |
        GlobalPositionTarget.IGNORE_YAW_RATE)


def yaw_of(q):
    x, y, z, w = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def ne_dist(lat1, lon1, lat2, lon2):
    rm, rn = 6335439.0, 6378137.0      # metres per radian (adequate for < 100 m)
    dn = math.radians(lat2 - lat1) * rm
    de = math.radians(lon2 - lon1) * rn * math.cos(math.radians(lat1))
    return dn, de


class Mission(Node):
    def __init__(self):
        super().__init__("plnd_a_mission")
        survey = yaml.safe_load(open(self.declare_parameter("survey_yaml", "").value))
        cfg = yaml.safe_load(open(self.declare_parameter("config_yaml", "").value))
        p = cfg.get("params", {})
        self.variant = cfg.get("variant", "plnd_a")
        self.h_app = float(p.get("h_app", 3.0))
        self.tol = float(p.get("arrive_tol_m", 0.3))
        self.hold = float(p.get("arrive_hold_s", 2.0))
        self.wp_timeout = float(p.get("waypoint_timeout_s", 120.0))
        self.lat, self.lon = float(survey["lat_deg"]), float(survey["lon_deg"])
        self.pos = self.q = self.fix = None
        self.speed = 0.0
        self.fcu = State()
        self.phase, self.t_phase, self.pending = "WAIT_FCU", time.time(), None
        self.arrive_since = None
        self.sp = self.create_publisher(GlobalPositionTarget, "/mavros/setpoint_raw/global", 10)
        self.st_pub = self.create_publisher(HimatState, "/himat/state", 20)
        self.ev = self.create_publisher(String, "/himat/events",
                                        QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(PoseStamped, "/mavros/local_position/pose", self._pose, qos_profile_sensor_data)
        self.create_subscription(TwistStamped, "/mavros/local_position/velocity_local", self._vel,
                                 qos_profile_sensor_data)
        self.create_subscription(NavSatFix, "/mavros/global_position/global", self._fix, qos_profile_sensor_data)
        self.create_subscription(State, "/mavros/state", self._state, 10)
        self.cli_mode = self.create_client(SetMode, "/mavros/set_mode")
        self.cli_arm = self.create_client(CommandBool, "/mavros/cmd/arming")
        self.cli_to = self.create_client(CommandTOL, "/mavros/cmd/takeoff")
        self.create_timer(0.05, self._tick)
        self._emit({"event": "controller_start", "variant": self.variant, "survey": "surveyed tag (lat/lon withheld)",
                    "params": p})

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _emit(self, d):
        self.ev.publish(String(data=json.dumps(d)))

    def _pose(self, m):
        p, q = m.pose.position, m.pose.orientation
        self.pos, self.q = np.array([p.x, p.y, p.z]), [q.x, q.y, q.z, q.w]

    def _vel(self, m):
        self.speed = math.hypot(m.twist.linear.x, m.twist.linear.y)

    def _fix(self, m):
        self.fix = (m.latitude, m.longitude)

    def _state(self, m):
        prev, self.fcu = self.fcu, m
        if prev.armed and not m.armed and self.phase in ("WAYPOINT", "LAND"):
            self._emit({"event": "transition", "t": self.now(), "frm": self.phase, "to": "DONE"})
            self._emit({"event": "disarmed", "t": self.now()})
            self.phase = "DONE"

    def _call(self, cli, req):
        return cli.call_async(req) if cli.service_is_ready() else None

    def _goto(self, new, **kw):
        self._emit({"event": "transition", "t": self.now(), "frm": self.phase, "to": new, **kw})
        self.phase, self.t_phase = new, time.time()

    def _tick(self):
        t = self.now()
        if self.phase == "WAIT_FCU":
            if self.fcu.connected and self.pos is not None:
                self.phase, self.t_phase = "ARMING", time.time()
        elif self.phase == "ARMING":
            if self.fcu.armed:
                self.pending = self._call(self.cli_to, CommandTOL.Request(altitude=self.h_app))
                self.phase, self.t_phase = "TAKEOFF", time.time()
            elif (self.pending is None or self.pending.done()) and time.time() - self.t_phase > 1.0:
                req = (self.cli_mode, SetMode.Request(custom_mode="GUIDED")) if self.fcu.mode != "GUIDED" \
                    else (self.cli_arm, CommandBool.Request(value=True))
                self.pending = self._call(*req)
                self.t_phase = time.time()
        elif self.phase == "TAKEOFF":
            if self.pos is not None and self.pos[2] >= 0.95 * self.h_app:
                self.yaw = yaw_of(self.q)
                self._emit({"event": "phase", "phase": "CORE", "t": t})
                self._goto("WAYPOINT")
        elif self.phase == "WAYPOINT":
            m = GlobalPositionTarget()
            m.header.stamp = self.get_clock().now().to_msg()
            m.coordinate_frame = GlobalPositionTarget.FRAME_GLOBAL_REL_ALT
            m.type_mask = MASK
            m.latitude, m.longitude, m.altitude = self.lat, self.lon, self.h_app
            m.yaw = float(self.yaw)
            self.sp.publish(m)
            d = math.hypot(*ne_dist(self.fix[0], self.fix[1], self.lat, self.lon)) if self.fix else 1e9
            if d < self.tol and self.speed < 0.2:
                self.arrive_since = self.arrive_since or t
            else:
                self.arrive_since = None
            timeout = time.time() - self.t_phase > self.wp_timeout
            if (self.arrive_since is not None and t - self.arrive_since >= self.hold) or timeout:
                self._call(self.cli_mode, SetMode.Request(custom_mode="LAND"))
                self._emit({"event": "mode_request", "t": t, "mode": "LAND",
                            "reason": "waypoint_timeout" if timeout else "arrived", "ekf_dist_to_survey_m": d})
                self._goto("LAND", reason="waypoint_timeout" if timeout else "arrived")
        elif self.phase == "LAND":
            if self.fcu.mode != "LAND" and time.time() - self.t_phase > 1.0:
                self._call(self.cli_mode, SetMode.Request(custom_mode="LAND"))
                self.t_phase = time.time()
        if self.pos is not None and self.phase in ("WAYPOINT", "LAND"):
            s = HimatState()
            s.header.stamp = self.get_clock().now().to_msg()
            s.header.frame_id = "map"
            s.state, s.variant = self.phase, self.variant
            s.vehicle_local.x, s.vehicle_local.y, s.vehicle_local.z = (float(v) for v in self.pos)
            s.guidance_age_s = s.landing_age_s = -1.0
            self.st_pub.publish(s)


def main():
    rclpy.init()
    n = Mission()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
