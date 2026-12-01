"""Field tag localizer (no ROS): AprilTag corners -> tag pose in the camera (PnP, same as apriltag_ros 'pnp')
-> body / local-ENU / level-relative observations with the SAME transforms as the ROS tag_localizer
(himat_perception.transforms, reused unchanged). Output dicts match what himat_control.node feeds HimatCore.

Tag frame (apriltag_ros convention, checked against logged sim runs in field/test/test_localizer.py):
x right, y up (tag image top), z out of the tag towards the camera. Detector corners come as lb, rb, rt, lt
(AprilRobotics order) = (-s/2,-s/2), (s/2,-s/2), (s/2,s/2), (-s/2,s/2); they are passed to IPPE_SQUARE in its
required order lt, rt, rb, lb.
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import cv2
import numpy as np

_SRC = Path(__file__).resolve().parents[2] / "src"
for p in ("himat_perception", "himat_control"):
    if str(_SRC / p) not in sys.path:
        sys.path.insert(0, str(_SRC / p))
from himat_perception.transforms import PoseBuffer, R_to_quat, quat_to_R, tag_in_frames  # noqa: E402


def object_points(s, order="apriltag_ros"):
    h = s / 2.0
    return np.array([[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]])   # IPPE_SQUARE order


def tag_pose_cam(corners, K, D, size):
    """-> p_cam (3), q_cam_tag (xyzw) or None. IPPE_SQUARE (planar square), like apriltag_ros pnp."""
    img = np.asarray(corners, np.float64).reshape(4, 2)[[3, 2, 1, 0]].reshape(4, 1, 2)   # lb,rb,rt,lt -> lt,rt,rb,lb
    ok, rvec, tvec = cv2.solvePnP(object_points(size), img, np.asarray(K, float).reshape(3, 3),
                                  None if D is None else np.asarray(D, float), flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None
    R, _ = cv2.Rodrigues(rvec)
    return tvec.ravel(), R_to_quat(R)


class FieldLocalizer:
    """cams: {name: {"K": 9 list, "D": list, "t": T_body_optical xyz, "R": 3x3}} (cameras.yaml / calibration);
    sizes: {tag_id: black edge m}."""

    def __init__(self, cams: dict, sizes: dict, pose_horizon_s=2.0, max_extrap_s=0.05):
        self.cams, self.sizes = cams, sizes
        self.poses = PoseBuffer(pose_horizon_s)
        self.max_extrap = max_extrap_s
        self.n_dropped_pose = 0

    def add_pose(self, t, p_enu, q_xyzw):
        self.poses.add(t, list(p_enu), list(q_xyzw))

    def observe(self, cam: str, t_img: float, dets: list[dict]):
        """dets: [{id, corners (4x2), decision_margin, px_mean}] -> list of observation dicts (node.py format)."""
        if not dets:
            return []
        look = self.poses.lookup(t_img, self.max_extrap)
        if look is None:
            self.n_dropped_pose += 1
            return []
        p_lb, q_lb, dt, extrap = look
        c = self.cams[cam]
        out = []
        for d in dets:
            if d["id"] not in self.sizes:
                continue
            pose = tag_pose_cam(d["corners"], c["K"], c.get("D"), self.sizes[d["id"]])
            if pose is None:
                continue
            p_cam, q_ct = pose
            p_body, p_local, R_lt, rng, view = tag_in_frames(p_cam, q_ct, c["t"], c["R"], p_lb, q_lb)
            xa = R_lt[:, 0]
            out.append({"t": t_img, "camera": cam, "tag_id": int(d["id"]), "p_local": [float(x) for x in p_local],
                        "yaw": math.atan2(xa[1], xa[0]), "range": float(rng),
                        "p_rel": [float(x) for x in (np.asarray(p_local) - np.asarray(p_lb))],
                        "p_cam": [float(x) for x in p_cam], "view_deg": float(view),
                        "decision_margin": float(d.get("decision_margin", 0.0)), "px": float(d.get("px_mean", 0.0)),
                        "pose_dt_s": float(dt), "pose_extrapolated": bool(extrap)})
        return out


def cams_from_yaml(cameras_yaml: dict, calib: dict | None = None):
    """cameras.yaml (generator) -> FieldLocalizer cams; calib {name: calibration yaml} overrides K/D."""
    out = {}
    for name, c in cameras_yaml.items():
        K, D = c["K"], c.get("D_plumb_bob")
        if calib and name in calib:
            K, D = calib[name]["K"], calib[name]["D"]
        out[name] = {"K": K, "D": D, "t": c["T_body_optical"]["xyz_m"], "R": c["T_body_optical"]["R"]}
    return out


__all__ = ["FieldLocalizer", "tag_pose_cam", "cams_from_yaml", "quat_to_R"]
