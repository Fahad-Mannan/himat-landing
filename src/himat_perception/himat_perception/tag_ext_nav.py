"""tag_ext_nav: GPS-free mode (M6). Tag observations -> /mavros/vision_pose/pose, then EKF source switch.

Subscribes  /himat/tags (TagObservationArray), /mavros/local_position/pose (attitude for the message)
Publishes   /mavros/vision_pose/pose (PoseStamped, map/ENU, stamp = image time), /himat/ext_nav_active (Bool,
            latched), /himat/events (JSON strings, same topic as the controller)
Calls       /mavros/cmd/command  MAV_CMD_SET_EKF_SOURCE_SET (42007), param1 = 2 (EK3_SRC2_* = external nav)
Parameters  layout_yaml (required) + ExtNavParams fields. Uses no ground truth.
"""
from __future__ import annotations

import json

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from mavros_msgs.srv import CommandLong
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Bool, String

from himat_msgs.msg import TagObservationArray

from .ext_nav import ExtNavParams, TagExtNav

MAV_CMD_SET_EKF_SOURCE_SET = 42007


class TagExtNavNode(Node):
    def __init__(self):
        super().__init__("tag_ext_nav")
        layout = yaml.safe_load(open(self.declare_parameter("layout_yaml", "").value))
        P = ExtNavParams()
        for k, v in vars(P).items():
            setattr(P, k, type(v)(self.declare_parameter(k, v).value))
        self.nav = TagExtNav(layout, P)
        self.q = None
        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(PoseStamped, "/mavros/vision_pose/pose", 20)
        self.active_pub = self.create_publisher(Bool, "/himat/ext_nav_active", latched)
        self.ev_pub = self.create_publisher(String, "/himat/events", QoSProfile(depth=100,
                                            durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.cli = self.create_client(CommandLong, "/mavros/cmd/command")
        self.create_subscription(PoseStamped, "/mavros/local_position/pose", self._pose, qos_profile_sensor_data)
        self.create_subscription(TagObservationArray, "/himat/tags", self._tags, 50)
        self.n_pub = 0
        self.switch_acked = None
        self.create_timer(5.0, lambda: self.get_logger().info(
            f"active {self.nav.active}, published {self.n_pub}, switch {self.switch_acked}"))

    def _event(self, d):
        self.ev_pub.publish(String(data=json.dumps(d)))

    def _pose(self, m):
        self.q = m.pose.orientation

    def _tags(self, m: TagObservationArray):
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        obs = [{"camera": o.camera, "tag_id": int(o.tag_id), "p_local": [o.p_local.x, o.p_local.y, o.p_local.z],
                "p_rel_level": [o.p_rel_level.x, o.p_rel_level.y, o.p_rel_level.z], "range_m": float(o.range_m)}
               for o in m.observations]
        p, s, ev = self.nav.update(t, obs)
        for e in ev:
            self._event(e)
            self.active_pub.publish(Bool(data=False))
        if p is None or self.q is None:
            return
        out = PoseStamped()
        out.header.stamp = m.header.stamp
        out.header.frame_id = "map"
        out.pose.position.x, out.pose.position.y, out.pose.position.z = (float(x) for x in p)
        out.pose.orientation = self.q
        self.pub.publish(out)
        self.n_pub += 1
        if self.nav.want_switch(t):
            self._switch(t)

    def _switch(self, t):
        if not self.cli.service_is_ready():
            self.nav.switch_requested = False           # retry on the next observation
            return
        req = CommandLong.Request(broadcast=False, command=MAV_CMD_SET_EKF_SOURCE_SET, confirmation=0,
                                  param1=2.0)
        fut = self.cli.call_async(req)

        def done(f):
            r = f.result()
            self.switch_acked = bool(r and r.success)
            self._event({"event": "ext_nav_source_switch", "t": t, "success": self.switch_acked,
                         "result": None if r is None else int(r.result)})
            if self.switch_acked:
                self.active_pub.publish(Bool(data=True))  # sim tools disable GPS on this
            else:
                self.nav.switch_requested = False
        fut.add_done_callback(done)


def main():
    rclpy.init()
    n = TagExtNavNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
