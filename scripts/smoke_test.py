#!/usr/bin/env python3
"""Static render + detection smoke test (label: ArduPilot-SITL world, no autopilot running).

For each scene a world is generated with the vehicle held at a fixed pose (gravity off),
gz sim runs headless, ros_gz_bridge + one apriltag_ros node per camera run, and this script
checks:
  * camera_info K and size match cameras.yaml;
  * ground-truth odometry is world-frame (matches the spawn pose);
  * the required tags are detected with the right IDs;
  * detected tag position (camera optical frame) matches the position predicted from
    Gazebo ground truth + cameras.yaml extrinsics + manifest tag poses;
  * tag orientation: detected tag axes vs. the tag frame in the manifest (texture orientation).
Outputs (git-ignored): data/smoke/<timestamp>/  -- images, logs, summary.json.
"""
from __future__ import annotations

import argparse
import datetime as dt
import json
import math
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import yaml
from PIL import Image as PILImage

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "sim"))
sys.path.insert(0, str(REPO / "scripts"))
from himat_sim.geometry import matrix_from_rpy  # noqa: E402
import simproc  # noqa: E402

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402
from apriltag_msgs.msg import AprilTagDetectionArray  # noqa: E402

# scene: vehicle pose [x, y, z, yaw_deg] (ENU, default heading north => yaw 90),
# required (camera, tag id) detections
SCENES = {
    "over": {"pose": [0.0, 0.0, 3.0, 90.0], "required": [("down", 1), ("front", 0)]},
    "start": {"pose": [0.0, -10.0, 3.0, 90.0], "required": [("front", 0)]},
}


def quat_to_R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
                     [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
                     [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)]])


class Collector(Node):
    def __init__(self, cams):
        super().__init__("himat_smoke")
        self.info, self.img, self.det, self.tf, self.odom = {}, {}, {}, {}, None
        for c in cams:
            self.create_subscription(CameraInfo, f"/himat/{c}/camera_info",
                                     lambda m, c=c: self.info.setdefault(c, m), 10)
            self.create_subscription(Image, f"/himat/{c}/image",
                                     lambda m, c=c: self.img.setdefault(c, m), qos_profile_sensor_data)
            self.create_subscription(AprilTagDetectionArray, f"/himat/{c}/detections",
                                     lambda m, c=c: self._det(c, m), 10)
        self.create_subscription(TFMessage, "/tf", self._tf, 100)
        self.create_subscription(Odometry, "/himat/ground_truth/odom", self._odom, 10)

    def _det(self, c, m):
        for d in m.detections:
            self.det.setdefault((c, d.id), []).append(d.decision_margin)

    def _tf(self, m):
        for t in m.transforms:
            tr, q = t.transform.translation, t.transform.rotation
            self.tf.setdefault(t.child_frame_id, []).append(
                (t.header.frame_id, [tr.x, tr.y, tr.z], [q.x, q.y, q.z, q.w]))

    def _odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.odom = ([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])


def save_image(msg: Image, path: Path):
    a = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    ch = {"rgb8": 3, "bgr8": 3, "mono8": 1}[msg.encoding]
    a = a.reshape(msg.height, msg.step)[:, : msg.width * ch].reshape(msg.height, msg.width, ch)
    if msg.encoding == "bgr8":
        a = a[..., ::-1]
    PILImage.fromarray(a.squeeze()).save(path)
    return float(a.mean())


def run_scene(scene: str, profile: str, out: Path, timeout_s: float) -> dict:
    spec = SCENES[scene]
    name = f"smoke_{scene}_{profile}"
    x, y, z, yaw = spec["pose"]
    subprocess.check_call([sys.executable, str(REPO / "scripts" / "gen_world.py"), "--quiet",
                           "--name", name, "--profile", profile, "--set", "vehicle.static=true",
                           "--set", f"spawn.pose_override=[{x},{y},{z},{yaw}]"])
    wdir = REPO / "sim" / "generated" / name
    man = yaml.safe_load((wdir / "manifest.yaml").read_text())
    cams = yaml.safe_load((wdir / "cameras.yaml").read_text())
    sdir = out / name
    procs = simproc.Procs(sdir / "logs")
    res = {"scene": scene, "profile": profile, "pose": spec["pose"], "checks": {}, "tags": {}}
    node = None
    try:
        simproc.gz_server(procs, wdir)
        time.sleep(3)
        simproc.bridge(procs, wdir)
        for c in cams:
            simproc.apriltag(procs, wdir, c)
        node = Collector(list(cams))
        t0 = time.time()
        req = spec["required"]
        while time.time() - t0 < timeout_s:
            rclpy.spin_once(node, timeout_sec=0.1)
            procs.check_alive()
            have = all(len(node.tf.get(f"{c}/tag{i}", [])) >= 10 for c, i in req)
            if have and len(node.info) == len(cams) and len(node.img) == len(cams) and node.odom:
                break
        for _ in range(30):  # a few more samples of optional detections
            rclpy.spin_once(node, timeout_sec=0.1)
        res["wall_s_to_complete"] = round(time.time() - t0, 1)

        # --- camera_info
        for c, cy in cams.items():
            m = node.info.get(c)
            ok = m is not None and m.width == cy["width"] and m.height == cy["height"] and \
                np.allclose(np.array(m.k), cy["K"], atol=1e-3) and m.header.frame_id == cy["frame_id"]
            res["checks"][f"camera_info_{c}"] = bool(ok)
            if c in node.img:
                res[f"image_mean_{c}"] = round(save_image(node.img[c], sdir / f"{c}.png"), 1)

        # --- ground truth (world frame)
        p_wb, q_wb = node.odom
        R_wb = quat_to_R(q_wb)
        yaw_gt = math.degrees(math.atan2(R_wb[1, 0], R_wb[0, 0]))
        res["ground_truth"] = {"xyz": [round(v, 4) for v in p_wb], "yaw_deg": round(yaw_gt, 3)}
        res["checks"]["ground_truth_world_frame"] = bool(
            np.allclose(p_wb, [x, y, z], atol=0.02) and abs(yaw_gt - yaw) < 0.5)

        # --- tags
        tags = {t["id"]: t for t in man["derived"]["tags"]}
        for c, cy in cams.items():
            T = cy["T_body_optical"]
            R_bc = np.array(T["R"])
            p_wc = np.array(p_wb) + R_wb @ np.array(T["xyz_m"])
            R_wc = R_wb @ R_bc
            for tid, t in tags.items():
                frame = f"{c}/tag{tid}"
                samples = node.tf.get(frame, [])
                n_det = len(node.det.get((c, tid), []))
                p_tag_w = np.array([t["pose"][0], t["pose"][1], t["core_height_m"]])
                exp = R_wc.T @ (p_tag_w - p_wc)
                entry = {"n_tf": len(samples), "n_det": n_det, "expected_cam_xyz": exp.round(4).tolist(),
                         "range_m": round(float(np.linalg.norm(exp)), 3)}
                if samples:
                    P = np.array([s[1] for s in samples])
                    med = np.median(P, axis=0)
                    err = float(np.linalg.norm(med - exp))
                    entry |= {"detected_cam_xyz_median": med.round(4).tolist(), "pos_err_m": round(err, 4),
                              "pos_err_pct_range": round(100 * err / entry["range_m"], 2),
                              "frame_id": samples[-1][0],
                              "decision_margin_median": round(float(np.median(node.det[(c, tid)])), 1)
                              if n_det else None}
                    # orientation: apriltag tag frame axes expressed in world
                    R_ct = quat_to_R(samples[-1][2])
                    R_wt = R_wc @ R_ct
                    R_tag_w = matrix_from_rpy(0, 0, t["pose"][5])   # manifest tag frame (x right, y top, z up)
                    ex, ey = R_tag_w[:, 0], R_tag_w[:, 1]
                    ax = R_wt[:, 0]
                    ang_x = math.degrees(math.atan2(np.dot(np.cross(ex, ax), [0, 0, 1]), np.dot(ex, ax)))
                    entry |= {"apriltag_axes_in_world": {k: R_wt[:, i].round(3).tolist()
                                                         for i, k in enumerate("xyz")},
                              "apriltag_x_vs_tag_right_deg": round(ang_x, 2),
                              "apriltag_y_dot_tag_top": round(float(np.dot(R_wt[:, 1], ey)), 3),
                              "apriltag_z_dot_world_up": round(float(np.dot(R_wt[:, 2], [0, 0, 1])), 3)}
                res["tags"][frame] = entry
        for c, tid in spec["required"]:
            e = res["tags"][f"{c}/tag{tid}"]
            res["checks"][f"detect_{c}_id{tid}"] = e["n_tf"] >= 10
            if e["n_tf"]:
                res["checks"][f"pos_{c}_id{tid}"] = e["pos_err_m"] <= max(0.02, 0.02 * e["range_m"])
                res["checks"][f"orient_{c}_id{tid}"] = abs(e["apriltag_x_vs_tag_right_deg"]) < 5
        res["pass"] = all(res["checks"].values())
    finally:
        if node is not None:
            node.destroy_node()
        procs.stop()
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scenes", default="over,start")
    ap.add_argument("--profiles", default="full,batch")
    ap.add_argument("--timeout", type=float, default=90)
    args = ap.parse_args()
    out = REPO / "data" / "smoke" / dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    out.mkdir(parents=True)
    rclpy.init()
    results = []
    try:
        for prof in args.profiles.split(","):
            for sc in args.scenes.split(","):
                print(f"=== scene {sc}, profile {prof}", flush=True)
                r = run_scene(sc, prof, out, args.timeout)
                results.append(r)
                print(json.dumps({"checks": r["checks"], "pass": r["pass"]}, indent=1), flush=True)
                for f, e in r["tags"].items():
                    if e["n_tf"]:
                        print(f"  {f}: range {e['range_m']} m, err {e['pos_err_m']} m "
                              f"({e['pos_err_pct_range']} %), x-axis {e['apriltag_x_vs_tag_right_deg']} deg, "
                              f"n={e['n_tf']}", flush=True)
                    else:
                        print(f"  {f}: not detected (range {e['range_m']} m)", flush=True)
    finally:
        rclpy.shutdown()
    (out / "summary.json").write_text(json.dumps(results, indent=1))
    ok = all(r["pass"] for r in results)
    print(f"\nSMOKE {'PASS' if ok else 'FAIL'}  -> {out}/summary.json")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
