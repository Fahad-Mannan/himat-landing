#!/usr/bin/env python3
"""ROS 2 touchdown detector on Gazebo ground truth (see sim/himat_sim/touchdown.py for the rule).

Subscribes  /himat/ground_truth/odom (nav_msgs/Odometry, world ENU, bridged from gz)
Publishes   /himat/touchdown (geometry_msgs/PointStamped, latched) once, at touchdown:
            point = model-origin position at touchdown in world ENU.
Logs the horizontal touchdown error relative to the landing-tag centre from the manifest.

  scripts/touchdown_node.py --manifest sim/generated/default/manifest.yaml
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "sim"))
from himat_sim.touchdown import TouchdownDetector  # noqa: E402

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import QoSProfile, DurabilityPolicy  # noqa: E402
from geometry_msgs.msg import PointStamped  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402


class TouchdownNode(Node):
    def __init__(self, manifest: dict, out_json: Path | None):
        super().__init__("himat_touchdown")
        cfg = manifest["config"]
        self.det = TouchdownDetector.from_config(cfg["touchdown"])
        land = next(t for t in manifest["derived"]["tags"] if t["role"] == "landing")
        self.tag_xy = land["pose"][:2]
        self.out_json = out_json
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(PointStamped, "/himat/touchdown", qos)
        self.create_subscription(Odometry, cfg["ground_truth"]["topic"], self.cb, 50)

    def cb(self, m: Odometry):
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        p = m.pose.pose.position
        hit = self.det.update(t, p.x, p.y, p.z)
        if hit is None:
            return
        msg = PointStamped()
        msg.header = m.header
        msg.point.x, msg.point.y, msg.point.z = hit["x"], hit["y"], hit["z"]
        self.pub.publish(msg)
        err = math.hypot(hit["x"] - self.tag_xy[0], hit["y"] - self.tag_xy[1])
        rec = {"touchdown_sim_time_s": hit["t"], "xyz_world_enu": [hit["x"], hit["y"], hit["z"]],
               "horizontal_error_to_landing_tag_m": err, "source": "gazebo ground truth",
               "rule": "z+vz (sim/himat_sim/touchdown.py)"}
        self.get_logger().info("TOUCHDOWN " + json.dumps(rec))
        if self.out_json:
            self.out_json.write_text(json.dumps(rec, indent=1))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--manifest", required=True)
    ap.add_argument("--out-json")
    args, ros_args = ap.parse_known_args()
    rclpy.init(args=ros_args)
    node = TouchdownNode(yaml.safe_load(Path(args.manifest).read_text()),
                         Path(args.out_json) if args.out_json else None)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
