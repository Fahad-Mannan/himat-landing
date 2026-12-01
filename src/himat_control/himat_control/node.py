"""himat_controller: ROS 2 wrapper around HimatCore (SIMULATION use via MAVROS on 127.0.0.1).

Subscribes /himat/tags, /mavros/local_position/pose, /mavros/state
Publishes  /mavros/setpoint_raw/local (velocity + yaw, ENU; MAVROS converts to NED)
           /himat/state (himat_msgs/HimatState, 20 Hz), /himat/events (std_msgs/String, JSON)
Services   /mavros/set_mode, /mavros/cmd/arming, /mavros/cmd/takeoff
Parameters layout_yaml (required), config_yaml (controller params + variant), auto_start (true)
Phases: WAIT_FCU -> ARMING -> TAKEOFF (MAVROS takeoff to h_app) -> core state machine -> LAND -> DONE.
"""
from __future__ import annotations

import json
import math
import time

import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import NavSatFix
from mavros_msgs.msg import PositionTarget, State
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode
from std_msgs.msg import String
from himat_msgs.msg import HimatState, TagObservationArray

from .core import HimatCore, Params
from . import handoff as H

MASK_VEL_YAW = (PositionTarget.IGNORE_PX | PositionTarget.IGNORE_PY | PositionTarget.IGNORE_PZ |
                PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY | PositionTarget.IGNORE_AFZ |
                PositionTarget.IGNORE_YAW_RATE)


def st(s):
    return s.sec + 1e-9 * s.nanosec


def yaw_of(q):
    x, y, z, w = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class Controller(Node):
    def __init__(self):
        super().__init__("himat_controller")
        layout = yaml.safe_load(open(self.declare_parameter("layout_yaml", "").value))
        cfg = yaml.safe_load(open(self.declare_parameter("config_yaml", "").value))
        self.auto_start = self.declare_parameter("auto_start", True).value
        sp = self.declare_parameter("survey_yaml", "").value
        self.survey = yaml.safe_load(open(sp)) if sp else None     # small-tag-only: surveyed landing tag
        self.fix = None
        P = Params(**{k: (tuple(v) if isinstance(v, list) else v) for k, v in cfg.get("params", {}).items()})
        self.variant = cfg.get("variant", "hard_switch")
        self.core = HimatCore(P, layout, H.make(cfg.get("handoff", "hard_switch"), **cfg.get("handoff_params", {})),
                              variant=self.variant)
        self.P = P
        self.pos = None
        self.q = None
        self.fcu = State()
        self.obs_buf = []
        self.phase = "WAIT_FCU"
        self.t_phase = time.time()
        self.n_events = 0
        self.sp_pub = self.create_publisher(PositionTarget, "/mavros/setpoint_raw/local", 10)
        self.state_pub = self.create_publisher(HimatState, "/himat/state", 20)
        self.ev_pub = self.create_publisher(String, "/himat/events",
                                            QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(PoseStamped, "/mavros/local_position/pose", self._pose, qos_profile_sensor_data)
        self.create_subscription(State, "/mavros/state", self._state, 10)
        self.create_subscription(NavSatFix, "/mavros/global_position/global",
                                 lambda m: setattr(self, "fix", (m.latitude, m.longitude)), qos_profile_sensor_data)
        self.create_subscription(TagObservationArray, "/himat/tags", self._tags, 50)
        self.cli_mode = self.create_client(SetMode, "/mavros/set_mode")
        self.cli_arm = self.create_client(CommandBool, "/mavros/cmd/arming")
        self.cli_to = self.create_client(CommandTOL, "/mavros/cmd/takeoff")
        self.pending = None
        self.create_timer(0.05, self._tick)
        self._emit({"event": "controller_start", "variant": self.variant, "params": P.__dict__ | {
            "handoff_cameras": list(P.handoff_cameras)}})

    # ---------------------------------------------------------------- io
    def _pose(self, m):
        p, q = m.pose.position, m.pose.orientation
        self.pos = np.array([p.x, p.y, p.z])
        self.q = [q.x, q.y, q.z, q.w]

    def _state(self, m):
        prev = self.fcu
        self.fcu = m
        if prev.armed and not m.armed and self.phase == "CORE":
            self.core.on_disarmed(self.now())
            self._flush_events()
            self.phase = "DONE"
            self._emit({"event": "disarmed", "t": self.now()})

    def _tags(self, m):
        for o in m.observations:
            R = o.q_local_tag
            # tag yaw = heading of the tag x axis in the local frame
            x, y, z, w = R.x, R.y, R.z, R.w
            xa = (1 - 2 * (y * y + z * z), 2 * (x * y + z * w))
            self.obs_buf.append({"t": st(o.header.stamp), "camera": o.camera, "tag_id": o.tag_id,
                                 "p_local": [o.p_local.x, o.p_local.y, o.p_local.z],
                                 "yaw": math.atan2(xa[1], xa[0]), "range": float(o.range_m),
                                 "p_rel": [o.p_rel_level.x, o.p_rel_level.y, o.p_rel_level.z]})

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _emit(self, d):
        self.ev_pub.publish(String(data=json.dumps(d, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))))

    def _flush_events(self):
        while self.n_events < len(self.core.events):
            self._emit(self.core.events[self.n_events])
            self.n_events += 1

    def _call(self, cli, req):
        if not cli.service_is_ready():
            return None
        return cli.call_async(req)

    def _send_vel(self, vel, yaw):
        m = PositionTarget()
        m.header.stamp = self.get_clock().now().to_msg()
        m.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        m.type_mask = MASK_VEL_YAW
        m.velocity.x, m.velocity.y, m.velocity.z = (float(v) for v in vel)
        m.yaw = float(yaw)
        self.sp_pub.publish(m)

    # ---------------------------------------------------------------- loop
    def _tick(self):
        t = self.now()
        if self.phase == "WAIT_FCU":
            if self.auto_start and self.fcu.connected and self.pos is not None:
                self.phase, self.t_phase = "ARMING", time.time()
                self._emit({"event": "phase", "phase": "ARMING", "t": t})
        elif self.phase == "ARMING":
            if self.fcu.armed:
                self.pending = self._call(self.cli_to, CommandTOL.Request(altitude=float(self.P.h_app)))
                self.phase, self.t_phase = "TAKEOFF", time.time()
                self._emit({"event": "phase", "phase": "TAKEOFF", "t": t})
            elif self.pending is None or self.pending.done():
                if time.time() - self.t_phase > 1.0:
                    if self.fcu.mode != "GUIDED":
                        self.pending = self._call(self.cli_mode, SetMode.Request(custom_mode="GUIDED"))
                    else:
                        self.pending = self._call(self.cli_arm, CommandBool.Request(value=True))
                    self.t_phase = time.time()
        elif self.phase == "TAKEOFF":
            if self.pos is not None and self.pos[2] >= 0.95 * self.P.h_app:
                self.core.start(t, self.pos, yaw_of(self.q))
                if self.survey is not None and cfgwp_needed(self.core):
                    if self.fix is None:
                        return                                   # wait for a GPS fix
                    # surveyed lat/lon -> local ENU through the EKF's own current GPS solution (as a
                    # GPS waypoint would be flown); the survey carries its own error draw
                    rm, rn = 6335439.0, 6378137.0
                    dn = math.radians(self.survey["lat_deg"] - self.fix[0]) * rm
                    de = math.radians(self.survey["lon_deg"] - self.fix[1]) * rn * math.cos(math.radians(self.fix[0]))
                    wp = self.pos[:2] + np.array([de, dn])
                    self.core.set_waypoint(wp)
                    self.core._event(t, "waypoint_set", wp_local=wp.tolist())
                self.phase = "CORE"
                self._emit({"event": "phase", "phase": "CORE", "t": t})
            elif time.time() - self.t_phase > 60:
                self._emit({"event": "takeoff_timeout", "t": t})
                self.phase = "DONE"
        elif self.phase == "CORE":
            obs, self.obs_buf = self.obs_buf, []
            if self.core.state in ("LAND", "ABORT", "DONE"):
                want = "LAND" if self.core.state == "LAND" else self.P.abort_mode
                if self.core.state != "DONE" and self.fcu.mode != want and time.time() - self.t_phase > 1.0:
                    self._call(self.cli_mode, SetMode.Request(custom_mode=want))   # re-request until set
                    self.t_phase = time.time()
                self.core.ingest(obs)
                self._publish_state(t)
                self._flush_events()
                return
            cmd = self.core.update(t, self.pos, obs)
            if cmd.mode_request:
                if cmd.zero_first:                 # tracked-descent exit: stop horizontal/vertical motion first
                    self._send_vel(np.zeros(3), cmd.yaw)
                self._call(self.cli_mode, SetMode.Request(custom_mode=cmd.mode_request))
                self.core._event(t, "mode_request", mode=cmd.mode_request,
                                 vehicle_local=self.pos.tolist())
            else:
                self._send_vel(cmd.vel, cmd.yaw)
            self._publish_state(t)
            self._flush_events()

    def _publish_state(self, t):
        s = self.core.status
        if not s:
            return
        m = HimatState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "map"
        m.state = self.core.state or ""
        m.variant = self.variant
        m.vehicle_local.x, m.vehicle_local.y, m.vehicle_local.z = (float(v) for v in self.pos)
        m.target_local.x, m.target_local.y, m.target_local.z = (float(v) for v in s["target"])
        m.cmd_vel.x, m.cmd_vel.y, m.cmd_vel.z = (float(v) for v in s["vel"])
        for name in ("pred_tagframe", "pred_enu"):
            v = s[name]
            setattr(m, name + "_valid", v is not None)
            if v is not None:
                p = getattr(m, name)
                p.x, p.y, p.z = (float(a) for a in v)
        m.landing_valid = s["landing_est"] is not None
        if m.landing_valid:
            m.landing_est.x, m.landing_est.y, m.landing_est.z = (float(a) for a in s["landing_est"])
        m.height_above_tag = float(s["h"])
        m.horiz_err_est = float(s["horiz_err_est"])
        m.guidance_age_s = float(s["guidance_age"])
        m.landing_age_s = float(s["landing_age"])
        self.state_pub.publish(m)


def cfgwp_needed(core):
    return not core.P.use_guidance


def main():
    rclpy.init()
    node = Controller()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
