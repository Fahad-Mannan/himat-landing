"""Pure-numpy frame transforms for HiMAT perception (no ROS imports; unit-tested).

Frames
  optical : camera optical frame (x right, y down, z forward), apriltag_ros TF parent
  tag     : apriltag_ros tag frame (x right, y image-top, z out of the tag) -- verified in sim/smoke test
  body    : base_link FLU (same as the Gazebo model frame and MAVROS base_link)
  local   : MAVROS local ENU ("map")
Quaternions are [x, y, z, w].
"""
from __future__ import annotations

import bisect
import math

import numpy as np


def quat_to_R(q) -> np.ndarray:
    x, y, z, w = q
    n = math.sqrt(x*x + y*y + z*z + w*w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
                     [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
                     [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)]])


def R_to_quat(R) -> list[float]:
    R = np.asarray(R)
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        w, x, y, z = 0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    else:
        i = int(np.argmax(np.diag(R)))
        if i == 0:
            s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
            w, x, y, z = (R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
        elif i == 1:
            s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
            w, x, y, z = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s
        else:
            s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
            w, x, y, z = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s
    q = np.array([x, y, z, w])
    return (q / np.linalg.norm(q)).tolist()


def slerp(q0, q1, a: float) -> np.ndarray:
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    d = float(np.dot(q0, q1))
    if d < 0:
        q1, d = -q1, -d
    if d > 0.9995:
        q = q0 + a * (q1 - q0)
        return q / np.linalg.norm(q)
    th = math.acos(d)
    return (math.sin((1 - a) * th) * q0 + math.sin(a * th) * q1) / math.sin(th)


class PoseBuffer:
    """Time-ordered vehicle poses (local ENU position, body->local quaternion) with interpolation."""

    def __init__(self, horizon_s: float = 2.0):
        self.horizon = horizon_s
        self.t: list[float] = []
        self.p: list[np.ndarray] = []
        self.q: list[np.ndarray] = []

    def add(self, t: float, p, q):
        if self.t and t <= self.t[-1]:
            if t == self.t[-1]:
                return
            # out-of-order sample: insert
            i = bisect.bisect_left(self.t, t)
            self.t.insert(i, t); self.p.insert(i, np.asarray(p, float)); self.q.insert(i, np.asarray(q, float))
        else:
            self.t.append(t); self.p.append(np.asarray(p, float)); self.q.append(np.asarray(q, float))
        while self.t and self.t[-1] - self.t[0] > self.horizon:
            self.t.pop(0); self.p.pop(0); self.q.pop(0)

    def lookup(self, t: float, max_extrap_s: float):
        """Return (p, q, dt_nearest, extrapolated) or None."""
        if not self.t:
            return None
        if t == self.t[-1] or t == self.t[0]:          # exact hit on a buffered sample
            j = len(self.t) - 1 if t == self.t[-1] else 0
            return self.p[j], self.q[j], 0.0, False
        if t < self.t[0] or t > self.t[-1]:
            j = 0 if t < self.t[0] else len(self.t) - 1
            dt = t - self.t[j]
            if abs(dt) > max_extrap_s:
                return None
            return self.p[j], self.q[j], dt, True
        i = bisect.bisect_right(self.t, t)
        t0, t1 = self.t[i - 1], self.t[i]
        a = (t - t0) / (t1 - t0)
        p = (1 - a) * self.p[i - 1] + a * self.p[i]
        q = slerp(self.q[i - 1], self.q[i], a)
        dt = t - (t0 if a < 0.5 else t1)
        return p, q, dt, False


def tag_in_frames(p_cam, q_cam_tag, t_body_cam, R_body_cam, p_local_body, q_local_body):
    """Camera-frame tag pose -> body and local positions, local tag orientation, range, view angle."""
    p_cam = np.asarray(p_cam, float)
    R_ct = quat_to_R(q_cam_tag)
    R_bc = np.asarray(R_body_cam, float)
    R_lb = quat_to_R(q_local_body)
    p_body = np.asarray(t_body_cam, float) + R_bc @ p_cam
    p_local = np.asarray(p_local_body, float) + R_lb @ p_body
    R_lt = R_lb @ R_bc @ R_ct
    rng = float(np.linalg.norm(p_cam))
    # view angle: between the line of sight (camera -> tag) and the tag normal pointing back at the camera
    n_cam = R_ct[:, 2]
    cosv = float(np.dot(-p_cam / rng, n_cam)) if rng > 0 else 1.0
    view = math.degrees(math.acos(max(-1.0, min(1.0, cosv))))
    return p_body, p_local, R_lt, rng, view


def quad_pixel_size(corners) -> float:
    c = np.asarray(corners, float).reshape(4, 2)
    return float(np.mean([np.linalg.norm(c[i] - c[(i + 1) % 4]) for i in range(4)]))
