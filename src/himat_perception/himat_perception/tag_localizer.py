"""tag_localizer: apriltag_ros detections + TF -> body- and local-frame tag observations.

Subscribes
  /tf                                  apriltag_ros poses ({cam}_camera_optical -> {cam}/tag{id})
  /himat/{cam}/detections              apriltag_msgs/AprilTagDetectionArray (margin, corners)
  /mavros/local_position/pose          vehicle pose in map (ENU), base_link FLU
Publishes
  /himat/tags                          himat_msgs/TagObservationArray, one message per camera image
Parameters
  cameras_yaml (str, required)         generated cameras.yaml (intrinsics + T_body_optical)
  pose_horizon_s (2.0), max_extrap_s (0.05), pair_timeout_s (0.5)
This node uses no ground truth.
"""
from __future__ import annotations

import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, Point, Quaternion
import numpy as np
from tf2_msgs.msg import TFMessage
from apriltag_msgs.msg import AprilTagDetectionArray
from himat_msgs.msg import TagObservation, TagObservationArray

from .transforms import PoseBuffer, tag_in_frames, R_to_quat, quad_pixel_size


def _t(stamp) -> float:
    return stamp.sec + 1e-9 * stamp.nanosec


class TagLocalizer(Node):
    def __init__(self):
        super().__init__("tag_localizer")
        path = self.declare_parameter("cameras_yaml", "").value
        if not path:
            raise RuntimeError("parameter cameras_yaml is required")
        self.max_extrap = self.declare_parameter("max_extrap_s", 0.05).value
        self.pair_timeout = self.declare_parameter("pair_timeout_s", 0.5).value
        self.poses = PoseBuffer(self.declare_parameter("pose_horizon_s", 2.0).value)
        # Pose time base. "receipt" (default): node clock (sim time) when the pose arrives. "header":
        # MAVROS header stamp, which comes from MAVROS FCU time sync and was seen to jump relative to
        # the sim clock (M2 seed 105), leaving no pose near the image stamps.
        self.pose_time = self.declare_parameter("pose_time_source", "receipt").value
        self.offsets = []          # header stamp - receipt time, for monitoring
        cams = yaml.safe_load(open(path))
        self.cams = {}
        for name, c in cams.items():
            T = c["T_body_optical"]
            self.cams[name] = {"frame": c["frame_id"], "t": T["xyz_m"], "R": T["R"]}
        self.frame_to_cam = {c["frame"]: n for n, c in self.cams.items()}
        # pending[(cam, stamp_ns)] = {"tf": {id: (p, q)}, "det": msg}
        self.pending: dict = {}
        self.n_pub = 0
        self.n_dropped_pose = 0
        self.pub = self.create_publisher(TagObservationArray, "/himat/tags", 20)
        self.create_subscription(PoseStamped, "/mavros/local_position/pose", self._pose, qos_profile_sensor_data)
        self.create_subscription(TFMessage, "/tf", self._tf, 100)
        for name in self.cams:
            self.create_subscription(AprilTagDetectionArray, f"/himat/{name}/detections",
                                     lambda m, n=name: self._det(n, m), 20)
        self.create_timer(5.0, self._report)
        self.get_logger().info(f"tag_localizer up; cameras: {list(self.cams)}")

    # ------------------------------------------------------------ inputs
    def _pose(self, m: PoseStamped):
        p, q = m.pose.position, m.pose.orientation
        t_rx = self.get_clock().now().nanoseconds * 1e-9
        t_hdr = _t(m.header.stamp)
        self.offsets.append(t_hdr - t_rx)
        if len(self.offsets) > 500:
            self.offsets = self.offsets[-500:]
        self.poses.add(t_rx if self.pose_time == "receipt" else t_hdr, [p.x, p.y, p.z], [q.x, q.y, q.z, q.w])

    def _tf(self, m: TFMessage):
        for tr in m.transforms:
            cam = self.frame_to_cam.get(tr.header.frame_id)
            if cam is None or "/tag" not in tr.child_frame_id:
                continue
            tid = int(tr.child_frame_id.rsplit("tag", 1)[1])
            key = (cam, tr.header.stamp.sec * 10**9 + tr.header.stamp.nanosec)
            ent = self.pending.setdefault(key, {"tf": {}, "det": None, "wall": self.get_clock().now()})
            v, r = tr.transform.translation, tr.transform.rotation
            ent["tf"][tid] = ([v.x, v.y, v.z], [r.x, r.y, r.z, r.w])
            self._try(key)

    def _det(self, cam: str, m: AprilTagDetectionArray):
        if not m.detections:
            return
        key = (cam, m.header.stamp.sec * 10**9 + m.header.stamp.nanosec)
        ent = self.pending.setdefault(key, {"tf": {}, "det": None, "wall": self.get_clock().now()})
        ent["det"] = m
        self._try(key)

    # ------------------------------------------------------------ fuse
    def _try(self, key):
        ent = self.pending.get(key)
        if ent is None or ent["det"] is None:
            return
        ids = [d.id for d in ent["det"].detections]
        if not all(i in ent["tf"] for i in ids):
            return
        del self.pending[key]
        cam, stamp_ns = key
        t = stamp_ns * 1e-9
        look = self.poses.lookup(t, self.max_extrap)
        if look is None:
            self.n_dropped_pose += 1
            return
        p_lb, q_lb, dt, extrap = look
        c = self.cams[cam]
        out = TagObservationArray()
        out.header.stamp = ent["det"].header.stamp
        out.header.frame_id = "map"
        for d in ent["det"].detections:
            p_cam, q_ct = ent["tf"][d.id]
            p_body, p_local, R_lt, rng, view = tag_in_frames(p_cam, q_ct, c["t"], c["R"], p_lb, q_lb)
            o = TagObservation()
            o.header = out.header
            o.camera = cam
            o.tag_id = d.id
            o.decision_margin = float(d.decision_margin)
            o.pixel_size = quad_pixel_size([[k.x, k.y] for k in d.corners])
            o.p_cam = Point(x=p_cam[0], y=p_cam[1], z=p_cam[2])
            o.q_cam_tag = Quaternion(x=q_ct[0], y=q_ct[1], z=q_ct[2], w=q_ct[3])
            o.p_body = Point(x=float(p_body[0]), y=float(p_body[1]), z=float(p_body[2]))
            o.p_local = Point(x=float(p_local[0]), y=float(p_local[1]), z=float(p_local[2]))
            rel = p_local - p_lb                      # = R_lb(t_img) @ p_body
            o.p_rel_level.x, o.p_rel_level.y, o.p_rel_level.z = float(rel[0]), float(rel[1]), float(rel[2])
            ql = R_to_quat(R_lt)
            o.q_local_tag = Quaternion(x=ql[0], y=ql[1], z=ql[2], w=ql[3])
            o.range_m = rng
            o.view_angle_deg = view
            o.pose_dt_s = float(dt)
            o.pose_extrapolated = bool(extrap)
            out.observations.append(o)
        self.pub.publish(out)
        self.n_pub += 1

    def _report(self):
        now = self.get_clock().now()
        stale = [k for k, e in self.pending.items() if (now - e["wall"]).nanoseconds * 1e-9 > self.pair_timeout]
        for k in stale:
            del self.pending[k]
        off = sorted(self.offsets)
        o_txt = (f"; MAVROS header-receipt offset med {off[len(off)//2]*1e3:.1f} ms "
                 f"[{off[0]*1e3:.1f}, {off[-1]*1e3:.1f}]") if off else ""
        self.get_logger().info(f"published {self.n_pub} arrays; dropped (no pose) {self.n_dropped_pose}; "
                               f"unpaired stale {len(stale)}{o_txt} (pose time: {self.pose_time})")


def main():
    rclpy.init()
    node = TagLocalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
