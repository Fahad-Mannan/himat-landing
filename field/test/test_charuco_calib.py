"""Synthetic end-to-end test: render the ChArUco board through a known pinhole camera (+ small distortion),
run field/tools/capture_calib.py (DirSource) and analysis/calibrate_charuco.py, check K and the FOV come back."""
import json
import math
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np
import pytest
import yaml

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "field"))
from himat_field import charuco as CH  # noqa: E402

W, H = 960, 600
K_TRUE = np.array([[600.0, 0, 482.0], [0, 600.0, 297.0], [0, 0, 1]])
D_TRUE = np.array([-0.05, 0.01, 0.0, 0.0, 0.0])


def render(board, rvec, tvec, px_per_m=4000):
    """Board image -> camera image via the exact point mapping (dense remap with distortion)."""
    sx, sy = CH.SQUARES_X, CH.SQUARES_Y
    sq = board.getSquareLength()
    bw, bh = int(sx * sq * px_per_m), int(sy * sq * px_per_m)
    bimg = board.generateImage((bw, bh), marginSize=0, borderBits=1)
    pad = 200
    bimg = cv2.copyMakeBorder(bimg, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=255)
    # for every camera pixel: undistort -> ray -> intersect board plane -> board pixel
    u, v = np.meshgrid(np.arange(W, dtype=np.float64), np.arange(H, dtype=np.float64))
    pts = np.stack([u.ravel(), v.ravel()], 1).reshape(-1, 1, 2)
    n = cv2.undistortPoints(pts, K_TRUE, D_TRUE).reshape(-1, 2)
    rays = np.column_stack([n, np.ones(len(n))])
    R, _ = cv2.Rodrigues(rvec)
    # board frame: X right, Y down (OpenCV board corners), plane Z = 0; camera point = R p + t
    tv = tvec.ravel()
    nrm, d0 = R[:, 2], float(R[:, 2] @ tv)
    s = d0 / (rays @ nrm)
    P = rays * s[:, None]
    pb = (P - tv) @ R                       # into board frame
    mx = (pb[:, 0] * px_per_m + pad).reshape(H, W).astype(np.float32)
    my = (pb[:, 1] * px_per_m + pad).reshape(H, W).astype(np.float32)
    bad = (s <= 0).reshape(H, W)
    img = cv2.remap(bimg, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=255)
    img[bad] = 255
    return img


@pytest.fixture(scope="module")
def images(tmp_path_factory):
    d = tmp_path_factory.mktemp("calib_imgs")
    board = CH.make_board()
    rng = np.random.default_rng(1)
    k = 0
    for i in range(24):
        ang = np.radians(rng.uniform(-35, 35, 3) * np.array([1, 1, 0.3]))
        rvec = cv2.Rodrigues(cv2.Rodrigues(np.array([ang[0], 0, 0]))[0] @ cv2.Rodrigues(np.array([0, ang[1], 0]))[0]
                             @ cv2.Rodrigues(np.array([0, 0, ang[2]]))[0])[0]
        z = rng.uniform(0.30, 0.55)
        c = np.array([rng.uniform(-0.45, 0.45) * z * W / 600, rng.uniform(-0.45, 0.45) * z * H / 600, z])
        R, _ = cv2.Rodrigues(rvec)
        centre_b = np.array([CH.SQUARES_X * 0.03 / 2, CH.SQUARES_Y * 0.03 / 2, 0])
        tvec = (c - R @ centre_b).reshape(3, 1)
        img = render(board, rvec, tvec)
        cv2.imwrite(str(d / f"img_{k:03d}.png"), img)
        k += 1
    return d


def test_capture_tool_dirsource(images, tmp_path):
    out = tmp_path / "cap"
    r = subprocess.run([sys.executable, str(REPO / "field/tools/capture_calib.py"), "--camera", "dir", "--dir",
                        str(images), "--n", "10", "--interval", "0", "--min-sharp", "0", "--out", str(out)],
                       capture_output=True, text=True, timeout=120)
    assert r.returncode == 0, r.stderr
    rows = (out / "index.csv").read_text().strip().splitlines()
    assert len(rows) >= 2                              # header + saved stills
    meta = json.loads((out / "meta.json").read_text())
    assert meta["board"]["n_inner_corners"] == 35 and meta["width"] == W


def test_calibration_recovers_K(images, tmp_path):
    out = tmp_path / "front_test.yaml"
    r = subprocess.run([sys.executable, str(REPO / "analysis/calibrate_charuco.py"), "--images", str(images),
                        "--camera", "front", "--out", str(out)], capture_output=True, text=True, timeout=300)
    assert r.returncode == 0, r.stdout + r.stderr
    cal = yaml.safe_load(out.read_text())
    K = np.array(cal["K"]).reshape(3, 3)
    assert cal["width"] == W and cal["height"] == H
    assert K[0, 0] == pytest.approx(600, rel=0.01) and K[1, 1] == pytest.approx(600, rel=0.01)
    assert K[0, 2] == pytest.approx(482, abs=3) and K[1, 2] == pytest.approx(297, abs=3)
    assert cal["D"][0] == pytest.approx(-0.05, abs=0.02)
    assert cal["rms_px"] < 0.5
    rep = json.loads(out.with_name("front_test_report.json").read_text())
    assert rep["front_mode_verdict"].startswith("BINNED")
    assert cal["fov_pinhole_of_K_deg"]["v"] == pytest.approx(math.degrees(2 * math.atan(300 / 600)), abs=0.5)
    # the generator reads it
    sys.path.insert(0, str(REPO / "sim"))
    from himat_sim import geometry as G
    i = G.calibrated_intrinsics(cal, W, H)
    assert i["fy"] == pytest.approx(K[1, 1])
