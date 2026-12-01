"""Unit tests for the HiMAT world generator (no Gazebo needed, except the gz sdf check)."""
import math
import os
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml
from PIL import Image

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "sim"))
from himat_sim import config as C  # noqa: E402
from himat_sim import geometry as G  # noqa: E402
from himat_sim import tags as T  # noqa: E402
from himat_sim.generate import generate, resolve  # noqa: E402
from himat_sim.touchdown import TouchdownDetector  # noqa: E402

CFG = C.load(REPO / "sim" / "config" / "default.yaml")


# ------------------------------------------------------------------ intrinsics
def test_down_intrinsics():
    """Native IMX296 readout measured on the Pi (2026-11-27): 1456x1088."""
    assert CFG["cameras"]["down"]["native_px"] == [1456, 1088]
    i = G.pinhole_intrinsics(CFG["cameras"]["down"], 1456, 1088)
    assert i["fx"] == pytest.approx(6.0 / 3.45e-3)            # 1739.13 px
    assert i["hfov_deg"] == pytest.approx(45.42, abs=0.01)
    assert i["vfov_deg"] == pytest.approx(34.74, abs=0.01)


def test_calibrated_intrinsics_scaling():
    cal = {"width": 1920, "height": 1200, "K": [1210.0, 0, 955.0, 0, 1205.0, 602.0, 0, 0, 1],
           "D": [-0.1, 0.02, 0, 0, 0], "distortion_model": "plumb_bob"}
    i = G.calibrated_intrinsics(cal, 960, 600)
    # pixel-centre convention for a 2x2 binned mode: c_b = (c_n + 0.5) / 2 - 0.5
    assert (i["fx"], i["fy"], i["cx"], i["cy"]) == pytest.approx((605.0, 602.5, 477.25, 300.75))
    assert i["D"] == cal["D"]
    # true angular FOV (barrel D) is wider than the pinhole FOV of K
    assert i["vfov_deg"] > i["pinhole_of_K_fov_deg"]["v"]
    e = G.calibrated_intrinsics(cal, 960, 600, render="equivalent_pinhole")
    assert e["D"] == [0.0] * 5 and e["vfov_deg"] == pytest.approx(i["vfov_deg"])
    h = G.edge_half_angles(e["fx"], e["fy"], e["cx"], e["cy"], 960, 600)       # pinhole edges = true edges
    for k in ("left", "right", "top", "bottom"):
        assert h[k] == pytest.approx(i["half_deg"][k], abs=1e-9)


def test_true_edge_angles_match_opencv():
    """Undistortion round trip vs OpenCV's projectPoints, on the real down calibration (strong barrel)."""
    cv2 = pytest.importorskip("cv2")
    cal = yaml.safe_load(open(REPO / "sim/config/calib/down_b0445_1456x1088.yaml"))
    K = np.array(cal["K"]).reshape(3, 3)
    pts = np.array([[-0.5, K[1, 2]], [1455.5, K[1, 2]], [K[0, 2], -0.5], [K[0, 2], 1087.5], [-0.5, -0.5]])
    xy = G.undistort_norm(np.column_stack([(pts[:, 0] - K[0, 2]) / K[0, 0], (pts[:, 1] - K[1, 2]) / K[1, 1]]), cal["D"])
    uv, _ = cv2.projectPoints(np.column_stack([xy, np.ones(len(xy))]), np.zeros(3), np.zeros(3), K, np.array(cal["D"]))
    assert np.abs(uv.reshape(-1, 2) - pts).max() < 1e-6
    h = G.calibrated_intrinsics(cal, 1456, 1088)["half_deg"]
    assert (h["left"], h["right"], h["top"], h["bottom"]) == pytest.approx((22.22, 23.98, 16.32, 17.29), abs=0.01)
    with pytest.raises(ValueError):
        G.calibrated_intrinsics(cal, 960, 640)


def test_front_intrinsics_full_and_binned():
    c = CFG["cameras"]["front"]
    full = G.pinhole_intrinsics(c, 1920, 1200)
    binned = G.pinhole_intrinsics(c, 960, 600)
    assert full["fx"] == pytest.approx(1200.0)
    assert binned["fx"] == pytest.approx(600.0)
    assert full["hfov_deg"] == pytest.approx(binned["hfov_deg"])
    assert full["hfov_deg"] == pytest.approx(77.32, abs=0.01)
    assert full["vfov_deg"] == pytest.approx(53.13, abs=0.01)


def test_non_uniform_scale_rejected():
    with pytest.raises(ValueError):
        G.pinhole_intrinsics(CFG["cameras"]["front"], 960, 540)


# ------------------------------------------------------------------ rotations
@pytest.mark.parametrize("rpy", [(0.1, -0.4, 2.0), (0, math.pi / 2 - 1e-3, 0), (-1.0, 0.3, -2.5)])
def test_rpy_roundtrip(rpy):
    R = G.matrix_from_rpy(*rpy)
    assert np.allclose(G.matrix_from_rpy(*G.rpy_from_matrix(R)), R, atol=1e-9)


def test_down_camera_axes():
    R = G.optical_axes("down")
    assert np.allclose(R[:, 2], [0, 0, -1])   # looks down
    assert np.allclose(R[:, 0], [1, 0, 0])    # image right (long axis) = forward
    assert np.isclose(np.linalg.det(R), 1)
    Rg = G.gzcam_from_optical(R)
    assert np.allclose(G.matrix_from_rpy(*G.rpy_from_matrix(Rg)), Rg)


@pytest.mark.parametrize("tilt", [30, 40, 55])
def test_front_camera_axes(tilt):
    R = G.optical_axes("front", tilt)
    t = math.radians(tilt)
    assert np.allclose(R[:, 2], [math.cos(t), 0, -math.sin(t)])
    assert np.allclose(R[:, 0], [0, -1, 0])
    assert R[2, 1] < 0                          # image down points down-ish
    r, p, y = G.rpy_from_matrix(G.gzcam_from_optical(R))
    assert (r, y) == pytest.approx((0, 0), abs=1e-9) and p == pytest.approx(t)


def test_quaternion():
    R = G.matrix_from_rpy(0.2, -0.3, 1.1)
    x, y, z, w = G.quat_from_matrix(R)
    Rq = np.array([[1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
                   [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
                   [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)]])
    assert np.allclose(Rq, R)


# ------------------------------------------------------------------ tags
def test_tag_source_and_core():
    for tid in (0, 1):
        assert T.sha256(T.source_path(tid)) == T.SOURCE_SHA256[tid]
        core = T.load_core(tid)
        assert core.shape == (8, 8)


def test_tag_texture_nearest_neighbour():
    img = np.array(T.core_texture(1, 100).convert("L"))
    assert img.shape == (800, 800)
    assert set(np.unique(img)) <= {0, 255}                  # no interpolation greys
    assert np.array_equal(img[::100, ::100], T.load_core(1))  # each cell is a uniform block


def test_tag_texture_decodes():
    cv2 = pytest.importorskip("cv2")
    d = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11))
    for tid in (0, 1):
        core = np.array(T.core_texture(tid, 20).convert("L"))
        img = np.pad(core, 60, constant_values=255)
        _, ids, _ = d.detectMarkers(img)
        assert ids is not None and ids.ravel().tolist() == [tid]


def test_measured_tag_geometry():
    g0 = T.tag_geometry(CFG["tags"]["guidance"])
    g1 = T.tag_geometry(CFG["tags"]["landing"])
    assert g0["printed_m"] == pytest.approx(0.900) and g0["border_in_cells"] == pytest.approx(0.8)
    assert g1["printed_m"] == pytest.approx(0.209)


# ------------------------------------------------------------------ layout
# 2026-11-26 comparison layout (guidance 2.0 m beyond landing, start 10 m); the defaults are the certified nominal.
COMPARISON = ["tags.offset_m=2.0", "approach.start_distance_m=10.0"]
PINHOLE = ["cameras.down.intrinsics_source=pinhole", "cameras.front.intrinsics_source=pinhole"]   # formula checks
@pytest.mark.parametrize("heading", [0, 90, 225])
def test_layout_guidance_beyond_landing(heading):
    cfg = C.apply_overrides(CFG, [f"approach.heading_deg={heading}"] + COMPARISON)
    d = resolve(cfg)
    land, guid = d["tags"]
    assert land["pose"][:2] == [0, 0]
    u = np.array(d["approach_unit_enu"])
    g = np.array(guid["pose"][:2])
    s = np.array(d["spawn_pose"][:2])
    assert np.allclose(g, 2.0 * u, atol=1e-6)               # 2 m beyond, along travel
    assert np.allclose(s, -10.0 * u, atol=1e-6)             # start 10 m before (comparison layout)
    assert np.allclose([math.cos(d["spawn_pose"][5]), math.sin(d["spawn_pose"][5])], u)


def test_spawn_randomisation_reproducible():
    ov = ["spawn.offset_max_m=1.0", "spawn.yaw_max_deg=10", "spawn.seed=7"]
    a, b = resolve(C.apply_overrides(CFG, ov)), resolve(C.apply_overrides(CFG, ov))
    assert a["spawn_pose"] == b["spawn_pose"]
    r = a["spawn_random"]
    assert math.hypot(r["dx"], r["dy"]) <= 1.0 and abs(r["dyaw_deg"]) <= 10


def test_ranges_and_sweep():
    assert C.check_ranges(CFG) == []
    assert C.check_ranges(C.apply_overrides(CFG, ["approach.altitude_m=7"]))
    assert C.check_ranges(C.apply_overrides(CFG, ["cameras.front.tilt_deg=56"]))
    assert C.check_ranges(C.apply_overrides(CFG, ["tags.offset_m=4.5"]))
    assert C.check_ranges(C.apply_overrides(CFG, ["tags.offset_m=0.5"]))   # overlap: below 0.6 m
    assert C.check_ranges(C.apply_overrides(CFG, ["tags.offset_m=0.6"])) == []
    grid = C.sweep_grid(["tags.offset_m=0:4:1", "cameras.front.tilt_deg=30:55:5"])
    assert len(grid) == 5 * 6
    with pytest.raises(KeyError):
        C.apply_overrides(CFG, ["approach.altitud_m=3"])


def test_overlap_flag():
    assert resolve(C.apply_overrides(CFG, ["tags.offset_m=0"]))["tags_overlap"]
    assert not resolve(C.apply_overrides(CFG, ["tags.offset_m=0.6"]))["tags_overlap"]


def test_batch_profile_rates():
    p = CFG["render_profiles"]
    assert p["batch"]["down"]["rate_hz"] == 20 and p["batch"]["front"]["rate_hz"] == 20
    assert p["full"]["down"]["rate_hz"] == 60 and p["full"]["front"]["rate_hz"] == 50


# ------------------------------------------------------------------ feasibility
def test_feasibility_formulas():
    f = G.feasibility(h=3, beta_d_deg=22.5, alpha_f_deg=53.13, theta_deg=40,
                      L_par=-2.0, R_acq=12, offset=2)
    b, a2, th = math.radians(22.5), math.radians(53.13 / 2), math.radians(40)
    assert f["overlap_margin_m"] == pytest.approx(3 * math.tan(b) - 3 / math.tan(th + a2) + 2.0, abs=1e-4)
    # at theta = theta_min, the margin is zero
    g = G.feasibility(h=3, beta_d_deg=22.5, alpha_f_deg=53.13, theta_deg=f["theta_min_deg"],
                      L_par=-2.0, R_acq=12, offset=2)
    assert g["overlap_margin_m"] == pytest.approx(0, abs=1e-3)


def test_feasibility_default_world():
    """Expected values from Fahad (2026-11-26): h = 3 m, tilt 40 deg, guidance 2.0 m beyond landing."""
    f = resolve(C.apply_overrides(CFG, COMPARISON + ["cameras.front.tilt_deg=40", "approach.altitude_m=3.0",
                                                     "approach.start_distance_m=10.0", PINHOLE[0], PINHOLE[1]]))["feasibility"]
    assert f["inputs"]["L_par_m"] == pytest.approx(-2.0)      # landing tag 2 m NEARER than guidance
    assert f["inputs"]["R_acq_m"] == pytest.approx(12.0)
    assert f["inputs"]["beta_d_deg"] == pytest.approx(22.71, abs=0.02)   # 1456 px (was 22.49 at 1440 px)
    assert f["inputs"]["alpha_f_deg"] == pytest.approx(53.1, abs=0.05)
    assert f["overlap_margin_m"] == pytest.approx(1.95, abs=0.015)
    assert f["theta_min_deg"] == pytest.approx(16.1, abs=0.2)
    assert f["theta_max_deg"] == pytest.approx(40.6, abs=0.05)
    assert f["tilt_window_nonempty"] and f["tilt_in_window"]


def test_L_par_sign_convention():
    # heading-independent; landing tag beyond guidance would be positive (not the HiMAT layout)
    for hd in (0, 90, 200):
        f = resolve(C.apply_overrides(CFG, [f"approach.heading_deg={hd}", "tags.offset_m=3.5"]))["feasibility"]
        sd = CFG["approach"]["start_distance_m"]
        assert f["inputs"]["L_par_m"] == pytest.approx(-3.5)
        assert f["inputs"]["R_acq_m"] == pytest.approx(sd + 3.5)


def test_certified_nominal_defaults():
    """Field design (2026-11-29): 0.65 m pad, tilt 49.0, h_app 4.0, R_start 7.0 m to ID 0, calibrated cameras (true
    edge angles), measured lever arms: m_full +0.468 m nominal (results/certified_field_design)."""
    d = resolve(CFG)
    assert CFG["tags"]["offset_m"] == pytest.approx(0.65)
    assert CFG["cameras"]["front"]["tilt_deg"] == pytest.approx(49.0)
    assert d["feasibility"]["inputs"]["R_acq_m"] == pytest.approx(7.0)
    full = d["feasibility"]["full_tag"]
    assert full["overlap_margin_full_tag_m"] == pytest.approx(0.4677, abs=0.002)
    assert full["inputs"]["alpha_near_deg"] == pytest.approx(23.92, abs=0.01)
    assert full["inputs"]["z_down_m"] == pytest.approx(-0.17) and full["inputs"]["x_front_m"] == pytest.approx(0.20)


# ------------------------------------------------------------------ touchdown
def _run_td(zs, dt=0.01):
    td = TouchdownDetector(z_ground_m=0.195)
    hit = None
    for i, z in enumerate(zs):
        r = td.update(i * dt, 1.0, 2.0, z)
        hit = hit or r
    return hit


def test_touchdown_detected_after_descent():
    up = np.linspace(0.195, 3.0, 300)
    down = np.linspace(3.0, 0.195, 600)          # 0.47 m/s descent
    rest = np.full(100, 0.195)
    hit = _run_td(np.concatenate([up, down, rest]))
    assert hit is not None and hit["t"] == pytest.approx(9.0, abs=0.15)


def test_no_touchdown_without_flight_or_while_hovering_low():
    assert _run_td(np.full(500, 0.195)) is None                       # never airborne
    hover = np.concatenate([np.linspace(0.195, 1.0, 100), np.full(500, 0.26)])
    hit = _run_td(hover)                                               # 6.5 cm above ground
    assert hit is None


# ------------------------------------------------------------------ end-to-end files
@pytest.mark.skipif(shutil.which("gz") is None, reason="gz not installed")
def test_generate_and_sdf_check(tmp_path):
    man = generate(CFG, tmp_path / "w")
    w = tmp_path / "w"
    for f in ("world.sdf", "models/himat_quad/model.sdf", "cameras.yaml", "gz_bridge.yaml",
              "apriltag_down.yaml", "apriltag_front.yaml", "manifest.yaml",
              "textures/tag36h11_id0.png", "textures/tag36h11_id1.png"):
        assert (w / f).is_file(), f
    cams = yaml.safe_load((w / "cameras.yaml").read_text())
    # calibrated front lens rendered as the equivalent pinhole (true edge angles) at the full-profile 1920 px
    assert cams["front"]["K"][0] == pytest.approx(2 * 635.586, abs=0.05)
    assert cams["front"]["D_plumb_bob"] == [0.0] * 5 and cams["front"]["real_lens"]["calib_D"][0] < 0
    assert "datasheet" in man["notes"]["front_camera_fov"]
    env = dict(os.environ, SDF_PATH=str(Path.home() / "ardupilot_gazebo" / "models"))
    r = subprocess.run(["gz", "sdf", "-k", str(w / "world.sdf")], capture_output=True, text=True, env=env)
    assert r.returncode == 0 and "Valid" in r.stdout, r.stdout + r.stderr
