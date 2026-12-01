"""Camera intrinsics, mounting rotations and the handoff feasibility check.

Frames
------
body   : base_link, FLU (x forward, y left, z up) -- Gazebo model convention.
optical: x right, y down, z along the optical axis (ROS camera_info / apriltag convention).
gzcam  : Gazebo camera sensor frame: x along the optical axis, y = image left, z = image up.
world  : Gazebo ENU.
"""
from __future__ import annotations

import math

import numpy as np


# ---------------------------------------------------------------- intrinsics
def pinhole_intrinsics(cam: dict, width: int, height: int) -> dict:
    """Pinhole intrinsics from focal length / pixel pitch, scaled to the render resolution.

    Binned modes (e.g. 960x600 on the 1920x1200 AR0234) keep the FOV and scale fx by width/native.
    """
    native_w, native_h = cam["native_px"]
    if abs(width / native_w - height / native_h) > 1e-9:
        raise ValueError(f"render size {width}x{height} is not a uniform scale of native "
                         f"{native_w}x{native_h}")
    scale = width / native_w
    f_px_native = cam["focal_length_mm"] / (cam["pixel_pitch_um"] * 1e-3)
    fx = fy = f_px_native * scale
    cx, cy = width / 2.0, height / 2.0
    return {
        "fx": fx, "fy": fy, "cx": cx, "cy": cy,
        "width": width, "height": height,
        "hfov_deg": math.degrees(2 * math.atan(width / 2 / fx)),
        "vfov_deg": math.degrees(2 * math.atan(height / 2 / fy)),
        "dfov_deg": math.degrees(2 * math.atan(math.hypot(width, height) / 2 / fx)),
        "half_deg": {"left": math.degrees(math.atan(width / 2 / fx)), "right": math.degrees(math.atan(width / 2 / fx)),
                     "top": math.degrees(math.atan(height / 2 / fy)), "bottom": math.degrees(math.atan(height / 2 / fy))},
    }


def distort_norm(xy, D):
    """OpenCV plumb_bob (Brown) forward model on normalized coordinates (..., 2); D = k1, k2, p1, p2[, k3]."""
    k1, k2, p1, p2, k3 = (list(D) + [0.0] * 5)[:5]
    xy = np.asarray(xy, float)
    x, y = xy[..., 0], xy[..., 1]
    r2 = x * x + y * y
    rad = 1 + k1 * r2 + k2 * r2 ** 2 + k3 * r2 ** 3
    return np.stack([x * rad + 2 * p1 * x * y + p2 * (r2 + 2 * x * x),
                     y * rad + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y], -1)


def undistort_norm(xy_d, D, iters=60):
    """Inverse of distort_norm (Newton, numeric Jacobian); round trip < 1e-9 px for our calibrations."""
    xd = np.asarray(xy_d, float)
    x = xd.copy()
    e = 1e-7
    for _ in range(iters):
        f = distort_norm(x, D) - xd
        J = np.stack([(distort_norm(x + [e, 0.0], D) - distort_norm(x, D)) / e,
                      (distort_norm(x + [0.0, e], D) - distort_norm(x, D)) / e], -1)
        x = x - np.linalg.solve(J, f[..., None])[..., 0]
    return x


def project_pixels(p_cam, fx, fy, cx, cy, D=None):
    """Optical-frame points (N, 3) -> pixels (N, 2) with the plumb_bob model (D None = pinhole)."""
    p = np.asarray(p_cam, float)
    xy = p[:, :2] / p[:, 2:3]
    if D is not None and any(abs(float(d)) > 0 for d in D):
        xy = distort_norm(xy, D)
    return np.column_stack([fx * xy[:, 0] + cx, fy * xy[:, 1] + cy])


def edge_half_angles(fx, fy, cx, cy, width, height, D=None):
    """TRUE angular half-FOVs [deg] from the optical axis to the image edges (pixel boundaries -0.5 and W-0.5),
    measured along the principal row / column (for barrel distortion the edge midpoint is the minimum along the
    edge). Asymmetric when (cx, cy) is off-centre. left/right = image u, top/bottom = image v."""
    pts = np.array([[-0.5, cy], [width - 0.5, cy], [cx, -0.5], [cx, height - 0.5]], float)
    xy = np.column_stack([(pts[:, 0] - cx) / fx, (pts[:, 1] - cy) / fy])
    if D is not None and any(abs(float(d)) > 0 for d in D):
        xy = undistort_norm(xy, D)
    a = [math.degrees(math.atan(abs(v))) for v in (xy[0, 0], xy[1, 0], xy[2, 1], xy[3, 1])]
    return {"left": a[0], "right": a[1], "top": a[2], "bottom": a[3]}


def calibrated_intrinsics(calib: dict, width: int, height: int, render: str = "K") -> dict:
    """Intrinsics from a calibration file (plumb_bob), scaled to the render size (equal or a uniform scale).

    render = "K": the calibrated K itself; hfov/vfov are the pinhole FOVs of K (D carried, not rendered).
    render = "equivalent_pinhole" (decision 2026-11-29): Gazebo Harmonic with ogre2 cannot render Brown distortion
      (gz-sensors builds the model, but only the ogre1 engine has a distortion pass). The sim renders a pinhole whose
      image edges lie at the TRUE edge angles of the real lens (undistorted with K and D, asymmetric with the real
      cx, cy): fx = W / (tan a_left + tan a_right), cx = fx tan a_left - 0.5, likewise fy, cy. The rendered images
      are distortion-free, so D = 0 for the sim; the real K and D are kept as calib_K / calib_D for the field.
      Pixel scale differs from the real lens (finer at the edges, coarser at the centre for barrel distortion).
    Every variant returns half_deg (true edge half-angles), and hfov/vfov = the true angular FOV.
    """
    cw, ch = calib["width"], calib["height"]
    if abs(width / cw - height / ch) > 1e-9:
        raise ValueError(f"render size {width}x{height} is not a uniform scale of calibrated {cw}x{ch}")
    k = width / cw
    K = calib["K"]
    D = list(calib.get("D", []))
    fx, fy, cx, cy = K[0] * k, K[4] * k, (K[2] + 0.5) * k - 0.5, (K[5] + 0.5) * k - 0.5
    half = edge_half_angles(fx, fy, cx, cy, width, height, D)
    out = {"width": width, "height": height, "half_deg": half, "calib_K": [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0],
           "calib_D": D, "distortion_model": calib.get("distortion_model", "plumb_bob"),
           "pinhole_of_K_fov_deg": {"h": math.degrees(math.atan((cx + 0.5) / fx) + math.atan((width - 0.5 - cx) / fx)),
                                    "v": math.degrees(math.atan((cy + 0.5) / fy) + math.atan((height - 0.5 - cy) / fy))},
           "render": render}
    if render == "K":
        out.update({"fx": fx, "fy": fy, "cx": cx, "cy": cy, "D": D})
    elif render == "equivalent_pinhole":
        tl, tr = math.tan(math.radians(half["left"])), math.tan(math.radians(half["right"]))
        tt, tb = math.tan(math.radians(half["top"])), math.tan(math.radians(half["bottom"]))
        efx, efy = width / (tl + tr), height / (tt + tb)
        out.update({"fx": efx, "fy": efy, "cx": efx * tl - 0.5, "cy": efy * tt - 0.5, "D": [0.0] * 5})
    else:
        raise ValueError(f"unknown render {render}")
    out["hfov_deg"] = half["left"] + half["right"]
    out["vfov_deg"] = half["top"] + half["bottom"]
    out["dfov_deg"] = math.degrees(2 * math.atan(math.hypot(math.tan(math.radians(out["hfov_deg"] / 2)),
                                                            math.tan(math.radians(out["vfov_deg"] / 2)))))
    return out


def fov_discrepancy(cam: dict, intr: dict) -> dict:
    ds = cam["datasheet_fov_deg"]
    out = {}
    for k, key in (("h", "hfov_deg"), ("v", "vfov_deg"), ("d", "dfov_deg")):
        out[k] = {"datasheet_deg": ds[k], "pinhole_deg": round(intr[key], 2),
                  "diff_deg": round(ds[k] - intr[key], 2)}
    return out


# ---------------------------------------------------------------- rotations
def rot_z(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def rpy_from_matrix(R: np.ndarray) -> tuple[float, float, float]:
    """SDF/ROS fixed-axis RPY: R = Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    pitch = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    if abs(math.cos(pitch)) > 1e-9:
        roll = math.atan2(R[2, 1], R[2, 2])
        yaw = math.atan2(R[1, 0], R[0, 0])
    else:  # gimbal lock: put everything in yaw
        roll = 0.0
        yaw = math.atan2(-R[0, 1], R[1, 1])
    return roll, pitch, yaw


def matrix_from_rpy(r: float, p: float, y: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p), math.sin(p),
                              math.cos(y), math.sin(y))
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def quat_from_matrix(R: np.ndarray) -> list[float]:
    """Return [x, y, z, w]."""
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


def optical_axes(camera: str, tilt_deg: float = 0.0) -> np.ndarray:
    """R_body_optical: columns are the optical x (image right), y (image down), z (view) in body."""
    if camera == "down":
        x = np.array([1.0, 0, 0])     # image right = forward (long axis along travel)
        z = np.array([0, 0, -1.0])    # looking straight down
    elif camera == "front":
        t = math.radians(tilt_deg)
        x = np.array([0, -1.0, 0])    # image right = vehicle right
        z = np.array([math.cos(t), 0, -math.sin(t)])
    else:
        raise ValueError(camera)
    y = np.cross(z, x)
    return np.column_stack([x, y, z])


def gzcam_from_optical(R_body_opt: np.ndarray) -> np.ndarray:
    """Gazebo sensor frame: X = optical z, Y = -optical x, Z = -optical y."""
    x_o, y_o, z_o = R_body_opt[:, 0], R_body_opt[:, 1], R_body_opt[:, 2]
    return np.column_stack([z_o, -x_o, -y_o])


# ---------------------------------------------------------------- feasibility
def feasibility(h: float, beta_d_deg: float, alpha_f_deg: float, theta_deg: float,
                L_par: float, R_acq: float, offset: float) -> dict:
    """Handoff feasibility check from the project notes file (geometry only, no detection model).

    m         = h tan(beta_d) - h cot(theta + alpha_f/2) - L_par
    theta_min = arccot(tan(beta_d) - L_par/h) - alpha_f/2
    theta_max = arctan(h / R_acq) + alpha_f/2
    h       : altitude above the tag plane
    beta_d  : down-camera half FOV along travel
    alpha_f : front-camera vertical FOV
    theta   : effective front tilt below horizontal (mount + vehicle pitch)
    L_par   : SIGNED distance of the landing tag BEYOND the guidance tag along the approach
              direction; negative when the landing tag is nearer than the guidance tag
              (HiMAT default: guidance 2.0 m beyond landing -> L_par = -2.0 m)
    R_acq   : horizontal range from the start (acquisition) point to the guidance tag
    Also: is the guidance tag inside the front view when the vehicle is directly over the
    landing tag (depression angle atan(h/offset) within theta +/- alpha_f/2)?
    """
    b, a2, th = math.radians(beta_d_deg), math.radians(alpha_f_deg) / 2, math.radians(theta_deg)
    m = h * math.tan(b) - h / math.tan(th + a2) - L_par
    arg = math.tan(b) - L_par / h
    theta_min = math.degrees(math.atan2(1.0, arg) - a2)  # arccot(arg), valid for arg <= 0 too
    theta_max = math.degrees(math.atan(h / R_acq) + a2)
    dep = 90.0 if offset <= 0 else math.degrees(math.atan(h / offset))
    lo, hi = theta_deg - math.degrees(a2), theta_deg + math.degrees(a2)
    return {
        "inputs": {"h_m": h, "beta_d_deg": round(beta_d_deg, 3), "alpha_f_deg": round(alpha_f_deg, 3),
                   "theta_deg": theta_deg, "L_par_m": L_par, "R_acq_m": R_acq, "offset_m": offset},
        "overlap_margin_m": round(m, 4),
        "theta_min_deg": round(theta_min, 3),
        "theta_max_deg": round(theta_max, 3),
        "tilt_window_nonempty": theta_min <= theta_max,
        "tilt_in_window": theta_min <= theta_deg <= theta_max,
        "guidance_depression_over_landing_deg": round(dep, 3),
        "front_view_band_deg": [round(lo, 3), round(hi, 3)],
        "guidance_in_front_view_over_landing": lo <= dep <= hi,
    }


def feasibility_full_tag(h: float, beta_d_deg: float, alpha_f_deg: float, theta_deg: float, L_par: float,
                         R_acq: float, s_landing: float, s_guidance: float, x_down: float = 0.0,
                         z_down: float = 0.0, x_front: float = 0.0, z_front: float = 0.0,
                         alpha_near_deg: float | None = None, alpha_far_deg: float | None = None) -> dict:
    """Size-aware version of feasibility(): both tags must be FULLY inside their views (black edges s_*),
    with the camera lever arms (x_* along travel, z_* up, body frame) included. Point-tag m is the
    special case s = 0, x = z = 0. Added 2026-11-27 after the coverage-logger validation run showed a 0.27 s
    detection gap at the nominal layout although the point-tag m = +0.40 m.

    m_full    = (x_d + h_d tan(beta_d) - s_L/2) - (x_f + h_f cot(theta + alpha_f/2) + s_G/2) - L_par
    theta_min = arccot((x_d + h_d tan(beta_d) - s_L/2 - x_f - s_G/2 - L_par) / h_f) - alpha_f/2
    theta_max = arctan(h_f / (R_acq - x_f + s_G/2)) + alpha_f/2      (far edge of ID 0 at acquisition)
    with h_d = h + z_down, h_f = h + z_front.
    Asymmetric front FOV (calibrated lens, 2026-11-29): alpha_f/2 is replaced by alpha_near (half-angle from the
    optical axis to the image edge nearer the vehicle, image bottom) in m_full and theta_min, and by alpha_far
    (image top) in theta_max. beta_d is the down camera's half-angle on the FORWARD side of travel.
    """
    b, th = math.radians(beta_d_deg), math.radians(theta_deg)
    an = math.radians(alpha_near_deg) if alpha_near_deg is not None else math.radians(alpha_f_deg) / 2
    af = math.radians(alpha_far_deg) if alpha_far_deg is not None else math.radians(alpha_f_deg) / 2
    hd, hf = h + z_down, h + z_front
    near_d = x_down + hd * math.tan(b) - s_landing / 2          # furthest landing-tag centre fully in the down view
    far_f = x_front + hf / math.tan(th + an) + s_guidance / 2   # nearest guidance-tag centre fully in the front view
    m = near_d - far_f - L_par
    arg = (near_d - x_front - s_guidance / 2 - L_par) / hf
    theta_min = math.degrees(math.atan2(1.0, arg) - an)
    theta_max = math.degrees(math.atan(hf / (R_acq - x_front + s_guidance / 2)) + af)
    return {"overlap_margin_full_tag_m": round(m, 4), "theta_min_full_tag_deg": round(theta_min, 3),
            "theta_max_full_tag_deg": round(theta_max, 3),
            "inputs": {"s_landing_m": s_landing, "s_guidance_m": s_guidance, "x_down_m": x_down, "z_down_m": z_down,
                       "x_front_m": x_front, "z_front_m": z_front, "beta_d_deg": beta_d_deg,
                       "alpha_near_deg": math.degrees(an), "alpha_far_deg": math.degrees(af)}}
