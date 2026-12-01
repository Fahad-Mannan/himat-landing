#!/usr/bin/env python3
"""ChArUco camera calibration on the OMEN (label bench). Reads the stills from field/tools/capture_calib.py.

  # 1) print the board (PDF at 1:1 scale; print at 100 % / "actual size", then measure a square):
  analysis/calibrate_charuco.py --make-board results/calibration/charuco_8x6_30mm
  # 2) calibrate (square size = MEASURED value after printing):
  analysis/calibrate_charuco.py --images data/calib/down_1456x1088 --camera down --square-mm 30.0 \
      --out sim/config/calib/down_b0445_1456x1088.yaml
  analysis/calibrate_charuco.py --images data/calib/front_960x600 --camera front --square-mm 30.0 \
      --out sim/config/calib/front_b0495_960x600.yaml

Outputs
  <out>.yaml         read by the world generator / certificate (sim/himat_sim/geometry.calibrated_intrinsics):
                     width, height, K (row-major 3x3), D, distortion_model, + FOVs, RMS, n
  <out>_report.json  per-image reprojection RMS, rejected images, intrinsic standard deviations, coverage,
                     FOV (pinhole of K and true angular FOV incl. distortion), datasheet / pinhole comparison,
                     and for the front camera at 960x600 the binned-vs-cropped verdict.
Model: OpenCV plumb_bob (k1, k2, p1, p2, k3) by default; --model rational adds k4-k6. Outlier rejection: images
with per-image RMS > max(3 x median, 1 px) are dropped once and the calibration is repeated (listed in the report).
"""
from __future__ import annotations

import argparse
import glob
import json
import math
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "field"))
from himat_field import charuco as CH  # noqa: E402

# expectations from sim/config/default.yaml (pinhole, f / pixel pitch) and the datasheets
EXPECT = {
    "down": {"f_mm": 6.0, "pitch_um": 3.45, "native": (1456, 1088), "datasheet_fov_deg": {"h": 45, "v": 33, "d": 55}},
    "front": {"f_mm": 3.6, "pitch_um": 3.0, "native": (1920, 1200), "datasheet_fov_deg": {"h": 82, "v": 66, "d": 95}},
}


def make_board(prefix, square_mm, marker_mm, px_per_mm=20, margin_mm=10.0):
    board = CH.make_board(square_mm, marker_mm)
    sx, sy = CH.SQUARES_X, CH.SQUARES_Y
    W, H = int(round(sx * square_mm * px_per_mm)), int(round(sy * square_mm * px_per_mm))
    img = board.generateImage((W, H), marginSize=0, borderBits=1)
    m = int(round(margin_mm * px_per_mm))
    img = cv2.copyMakeBorder(img, m, m, m, m, cv2.BORDER_CONSTANT, value=255)
    Path(prefix).parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(f"{prefix}.png", img)
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    wmm, hmm = img.shape[1] / px_per_mm, img.shape[0] / px_per_mm
    fig = plt.figure(figsize=(wmm / 25.4, hmm / 25.4))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.imshow(img, cmap="gray", vmin=0, vmax=255, interpolation="nearest")
    ax.axis("off")
    fig.savefig(f"{prefix}.pdf")                               # page = board + margin, exact physical size
    plt.close(fig)
    meta = dict(CH.board_meta(board), page_mm=[round(wmm, 2), round(hmm, 2)], margin_mm=margin_mm,
                print_note="Print at 100 % (actual size, no 'fit to page'). Measure the length of 7 squares along "
                           "the long side and divide by 7; pass it as --square-mm.")
    Path(f"{prefix}.json").write_text(json.dumps(meta, indent=1))
    print(json.dumps(meta, indent=1))


def angular_fov(K, D, w, h, model):
    """True angular FOV [deg] across the image centre lines and diagonal, including distortion."""
    def ang(p1, p2):
        pts = np.array([[p1], [p2]], np.float64)
        u = cv2.undistortPoints(pts, K, D).reshape(-1, 2)
        v = np.column_stack([u, np.ones(2)])
        v /= np.linalg.norm(v, axis=1, keepdims=True)
        return math.degrees(math.acos(float(np.clip(v[0] @ v[1], -1, 1))))
    cx, cy = K[0, 2], K[1, 2]
    return {"h": ang((0, cy), (w - 1, cy)), "v": ang((cx, 0), (cx, h - 1)), "d": ang((0, 0), (w - 1, h - 1))}


def calibrate(obj, img, size, flags):
    rms, K, D, rv, tv, sd_int, sd_ext, per_view = cv2.calibrateCameraExtended(obj, img, size, None, None, flags=flags)
    return rms, K, D, rv, tv, sd_int.ravel(), per_view.ravel()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--make-board", metavar="PREFIX")
    ap.add_argument("--images")
    ap.add_argument("--camera", choices=["down", "front", "other"], default="other")
    ap.add_argument("--square-mm", type=float, default=CH.SQUARE_MM, help="MEASURED printed square size")
    ap.add_argument("--legacy", action="store_true", help="board printed with OpenCV's legacy ChArUco layout")
    ap.add_argument("--marker-mm", type=float, default=None, help="default: square * 22/30")
    ap.add_argument("--model", choices=["plumb_bob", "rational"], default="plumb_bob")
    ap.add_argument("--min-corners", type=int, default=8)
    ap.add_argument("--out")
    a = ap.parse_args()
    if a.make_board:
        make_board(a.make_board, a.square_mm, a.marker_mm if a.marker_mm else CH.MARKER_MM * a.square_mm / CH.SQUARE_MM)
        return
    if not (a.images and a.out):
        ap.error("--images and --out are required (or --make-board)")

    board = CH.make_board(a.square_mm, a.marker_mm, legacy=a.legacy)
    det = CH.Detector(board)
    objp_all = np.asarray(board.getChessboardCorners(), np.float32)
    files = sorted(sum((glob.glob(os.path.join(a.images, e)) for e in ("*.png", "*.jpg", "*.pgm")), []))
    if not files:
        sys.exit(f"no images in {a.images}")
    obj, imgp, used, skipped, size = [], [], [], [], None
    for f in files:
        g = cv2.imread(f, cv2.IMREAD_GRAYSCALE)
        if size is None:
            size = (g.shape[1], g.shape[0])
        elif (g.shape[1], g.shape[0]) != size:
            sys.exit(f"{f}: size {g.shape[1]}x{g.shape[0]} differs from {size}")
        cc, ci, _ = det.detect(g)
        n = 0 if cc is None else len(cc)
        if n < a.min_corners:
            skipped.append({"file": os.path.basename(f), "corners": n})
            continue
        obj.append(objp_all[ci.ravel()].reshape(-1, 1, 3))
        imgp.append(cc.reshape(-1, 1, 2).astype(np.float32))
        used.append({"file": os.path.basename(f), "corners": n})
    if len(obj) < 6:
        sys.exit(f"only {len(obj)} usable images (>= 6 needed, >= 20 recommended)")
    w, h = size
    flags = cv2.CALIB_RATIONAL_MODEL if a.model == "rational" else 0
    rms, K, D, rv, tv, sd, per_view = calibrate(obj, imgp, size, flags)
    thr = max(3 * float(np.median(per_view)), 1.0)
    bad = [i for i, e in enumerate(per_view) if e > thr]
    rejected = []
    if bad and len(obj) - len(bad) >= 6:
        rejected = [dict(used[i], rms_px=round(float(per_view[i]), 3)) for i in bad]
        keep = [i for i in range(len(obj)) if i not in bad]
        obj, imgp, used = [obj[i] for i in keep], [imgp[i] for i in keep], [used[i] for i in keep]
        rms, K, D, rv, tv, sd, per_view = calibrate(obj, imgp, size, flags)
    for u, e in zip(used, per_view):
        u["rms_px"] = round(float(e), 4)
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    pin = {"h": math.degrees(2 * math.atan(w / 2 / fx)), "v": math.degrees(2 * math.atan(h / 2 / fy)),
           "d": math.degrees(2 * math.atan(math.hypot(w, h) / 2 / math.sqrt(fx * fy)))}
    true_fov = angular_fov(K, D, w, h, a.model)
    cov, grid = CH.coverage(imgp, w, h)
    names = ["fx", "fy", "cx", "cy", "k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6"]
    rep = {"label": "bench", "script": "analysis/calibrate_charuco.py", "time_local": time.strftime("%Y-%m-%d %H:%M:%S"),
           "camera": a.camera, "images_dir": str(a.images), "width": w, "height": h,
           "board": CH.board_meta(board), "model": a.model, "n_images_found": len(files),
           "n_images_used": len(used), "n_corners_used": int(sum(u["corners"] for u in used)),
           "rms_px": round(float(rms), 4), "per_view_rms_px_median": round(float(np.median(per_view)), 4),
           "per_view_rms_px_max": round(float(np.max(per_view)), 4), "rejected_outliers": rejected,
           "skipped_too_few_corners": skipped, "coverage_6x4": round(cov, 3),
           "K": K.ravel().round(4).tolist(), "D": D.ravel().round(6).tolist(),
           "intrinsic_std": {n: round(float(s), 5) for n, s in zip(names, sd) if s > 0},
           "fov_pinhole_of_K_deg": {k: round(v, 2) for k, v in pin.items()},
           "fov_angular_incl_distortion_deg": {k: round(v, 2) for k, v in true_fov.items()},
           "images": used}
    if a.camera in EXPECT:
        e = EXPECT[a.camera]
        f_native = e["f_mm"] / (e["pitch_um"] * 1e-3)
        scale_bin = w / e["native"][0]
        f_bin, f_crop = f_native * scale_bin, f_native             # binned: f scales; crop: f stays native
        rep["expected"] = {"pinhole_fx_if_binned_or_native_px": round(f_bin, 1),
                           "pinhole_fx_if_cropped_px": round(f_crop, 1),
                           "datasheet_fov_deg": e["datasheet_fov_deg"],
                           "fx_rel_diff_vs_binned": round(float(fx / f_bin - 1), 4)}
        if a.camera == "front" and (w, h) != e["native"]:
            rel_b, rel_c = abs(fx / f_bin - 1), abs(fx / f_crop - 1)
            rep["front_mode_verdict"] = ("BINNED (full FOV)" if rel_b < rel_c else "CROPPED (reduced FOV)") + \
                f": fx {fx:.1f} px vs {f_bin:.0f} (binned) / {f_crop:.0f} (cropped)"
    calib = {"camera": a.camera, "label": "bench", "source": "analysis/calibrate_charuco.py",
             "images_dir": str(a.images), "date": time.strftime("%Y-%m-%d"), "width": w, "height": h,
             "K": [round(float(x), 4) for x in K.ravel()], "D": [round(float(x), 6) for x in D.ravel()],
             "distortion_model": "rational_polynomial" if a.model == "rational" else "plumb_bob",
             "rms_px": round(float(rms), 4), "n_images": len(used),
             "fov_pinhole_of_K_deg": rep["fov_pinhole_of_K_deg"],
             "fov_angular_incl_distortion_deg": rep["fov_angular_incl_distortion_deg"],
             "board": {"square_m": CH.board_meta(board)["square_m"], "marker_m": CH.board_meta(board)["marker_m"],
                       "squares": [CH.SQUARES_X, CH.SQUARES_Y], "dictionary": CH.DICT_NAME}}
    out = Path(a.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(yaml.safe_dump(calib, sort_keys=False))
    out.with_name(out.stem + "_report.json").write_text(json.dumps(rep, indent=1))
    print(f"{a.camera} {w}x{h}: {len(used)} images ({len(rejected)} outliers rejected, {len(skipped)} with too few corners), "
          f"RMS {rms:.3f} px (per image median {np.median(per_view):.3f}, max {np.max(per_view):.3f})")
    print(f"  fx {fx:.1f} fy {fy:.1f} cx {cx:.1f} cy {cy:.1f}   D {np.round(D.ravel(), 4).tolist()}")
    print(f"  FOV (pinhole of K) H {pin['h']:.2f} V {pin['v']:.2f} D {pin['d']:.2f} deg; "
          f"angular incl. distortion H {true_fov['h']:.2f} V {true_fov['v']:.2f} D {true_fov['d']:.2f} deg")
    print(f"  image coverage {cov * 100:.0f}% of 6x4 cells")
    if "front_mode_verdict" in rep:
        print("  FRONT MODE:", rep["front_mode_verdict"])
    print(f"wrote {out} and {out.with_name(out.stem + '_report.json')}")


if __name__ == "__main__":
    main()
