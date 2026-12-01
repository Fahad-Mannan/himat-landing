#!/usr/bin/env python3
"""Capture ChArUco calibration stills on the Pi (plain Python, no ROS). Label: bench.

Saves ~30 grey PNG stills per camera at the flight resolution and prints, for every candidate frame, how many
ChArUco corners were found, so you know when the set is good. A frame is SAVED only if
  - at least --min-corners of the 35 inner corners are found (default 12),
  - it is sharp enough (Laplacian variance inside the board >= --min-sharp; move slowly or hold still),
  - its board pose differs from every saved one (board centre moved >= 8 % of the image width, or board size
    changed >= 15 %, or board tilt changed >= 10 deg, from a PnP with the nominal pinhole K),
  - and at least --interval s passed since the last save.
The tool also tracks how much of the image (6 x 4 grid) has been covered by corners; aim for >= 90 %,
with the board near the corners/edges of the image and tilted 20-45 deg in several directions.

  # down camera (B0445, CSI) at the flight mode 1456x1088:
  python3 field/tools/capture_calib.py --camera down --n 30 --out ~/calib/down_1456x1088
  # front camera (B0495, USB3; stable path /dev/v4l/by-id/..., --device auto) at 960x600:
  python3 field/tools/capture_calib.py --camera front --n 30 --out ~/calib/front_960x600
  # optional, for the binned-vs-cropped question: a few frames of the front camera at 1920x1200
  python3 field/tools/capture_calib.py --camera front --width 1920 --height 1200 --fps 15 --n 15 --out ~/calib/front_1920x1200
  # manual mode: press Enter to try a save (no auto-save):
  python3 field/tools/capture_calib.py --camera down --manual --out ~/calib/down_manual

Fixed exposure for the down camera (reduces blur): --exposure-us 2000 --gain 4. Output: PNGs, index.csv
(file, corners, markers, sharpness, board centre/size/tilt), meta.json (camera info, board, settings).
Copy the output folders to the OMEN and run analysis/calibrate_charuco.py.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from himat_field import charuco as CH  # noqa: E402
from himat_field.cameras import DirSource, LatestFrameGrabber, clock_offsets, open_camera  # noqa: E402


F_NOMINAL_PX = {"down": 6.0 / 3.45e-3, "front": 3.6 / 3.0e-3}   # pinhole f at native width (1456 / 1920 px)
NATIVE_W = {"down": 1456, "front": 1920}


def board_pose_summary(cc, ci, board, w, h, f_px):
    """Board centre [px], apparent size [px] and tilt [deg] (board normal vs optical axis, from solvePnP with the
    nominal pinhole K; only used to decide whether a pose is new)."""
    p = cc.reshape(-1, 2).astype(np.float64)
    ctr = p.mean(0)
    size = float(np.sqrt(cv2.contourArea(cv2.convexHull(p.astype(np.float32)))))
    tilt = 0.0
    if len(p) >= 6:
        obj = np.asarray(board.getChessboardCorners(), np.float64)[ci.ravel()]
        K = np.array([[f_px, 0, w / 2], [0, f_px, h / 2], [0, 0, 1.0]])
        ok, rvec, _ = cv2.solvePnP(obj, p, K, None, flags=cv2.SOLVEPNP_IPPE)
        if ok:
            R, _ = cv2.Rodrigues(rvec)
            tilt = float(math.degrees(math.acos(min(1.0, abs(R[2, 2])))))
    return ctr, size, tilt


def is_new(pose, saved, w):
    ctr, size, tilt = pose
    for c2, s2, t2 in saved:
        if (np.linalg.norm(ctr - c2) < 0.08 * w and abs(size - s2) < 0.15 * max(s2, 1)
                and abs(tilt - t2) < 10):
            return False
    return True


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--camera", choices=["down", "front", "dir"], required=True)
    ap.add_argument("--dir", help="--camera dir: replay images from this folder (testing)")
    ap.add_argument("--width", type=int)
    ap.add_argument("--height", type=int)
    ap.add_argument("--fps", type=float)
    ap.add_argument("--device", default="auto", help="front camera: /dev/v4l/by-id/<name> or auto (stable path)")
    ap.add_argument("--exposure-us", type=int, help="down: fixed exposure [us] (default auto)")
    ap.add_argument("--gain", type=float, help="down: fixed analogue gain")
    ap.add_argument("--n", type=int, default=30, help="stills to save")
    ap.add_argument("--min-corners", type=int, default=12)
    ap.add_argument("--min-sharp", type=float, default=40.0, help="Laplacian variance inside the board")
    ap.add_argument("--interval", type=float, default=1.0, help="min seconds between saves")
    ap.add_argument("--square-mm", type=float, default=CH.SQUARE_MM)
    ap.add_argument("--legacy", action="store_true", help="board printed with OpenCV's legacy ChArUco layout")
    ap.add_argument("--marker-mm", type=float, default=None)
    ap.add_argument("--manual", action="store_true", help="save only when Enter is pressed")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()

    out = Path(a.out).expanduser()
    out.mkdir(parents=True, exist_ok=True)
    board = CH.make_board(a.square_mm, a.marker_mm, legacy=a.legacy)
    det = CH.Detector(board)
    if a.camera == "down":
        src = open_camera("down", width=a.width or 1456, height=a.height or 1088, fps=a.fps or 30,
                          exposure_us=a.exposure_us, gain=a.gain)
    elif a.camera == "front":
        src = open_camera("front", device=a.device, width=a.width or 960, height=a.height or 600, fps=a.fps or 30)
    else:
        src = DirSource(a.dir, name="dir")
    w, h = src.width, src.height
    f_px = F_NOMINAL_PX.get(a.camera, 1.0 * w) * w / NATIVE_W.get(a.camera, w)   # binned scaling assumed
    meta = {"label": "bench", "tool": "field/tools/capture_calib.py", "time_local": time.strftime("%Y-%m-%d %H:%M:%S"),
            "camera_info": src.info, "width": w, "height": h, "board": CH.board_meta(board),
            "settings": vars(a), "clocks": clock_offsets()}
    (out / "meta.json").write_text(json.dumps(meta, indent=1, default=str))
    print(f"[{a.camera}] {w}x{h}  board {CH.SQUARES_X}x{CH.SQUARES_Y}, {CH.N_CORNERS} inner corners. "
          f"Saving {a.n} stills to {out}. Ctrl-C to stop.")

    grab = LatestFrameGrabber(src)
    saved_poses, all_corners, rows = [], [], []
    seq, t_last = 0, 0.0
    want = None
    if a.manual:
        import threading
        want = threading.Event()

        def stdin_loop():
            for _ in sys.stdin:
                want.set()
        threading.Thread(target=stdin_loop, daemon=True).start()
        print("Manual mode: press Enter to save the current frame (if the board is found).")
    try:
        while len(rows) < a.n:
            f = grab.latest(seq, timeout=3.0)
            if f is None:
                print("no frame:", grab.error)
                break
            seq = f.seq
            cc, ci, nm = det.detect(f.gray)
            nc = 0 if cc is None else len(cc)
            sharp = CH.sharpness(f.gray, cc) if nc else 0.0
            cov, _ = CH.coverage(all_corners, w, h)
            status = f"frame {seq:5d}: corners {nc:2d}/{CH.N_CORNERS} markers {nm:2d} sharp {sharp:6.0f} | " \
                     f"saved {len(rows):2d}/{a.n} coverage {cov * 100:3.0f}%"
            ok = nc >= a.min_corners and sharp >= a.min_sharp
            reason = ""
            if a.manual:
                if not want.is_set():
                    print(status, end="\r", flush=True)
                    continue
                want.clear()
                if not ok:
                    print(f"\n  not saved: corners {nc} (need {a.min_corners}) / sharpness {sharp:.0f} (need {a.min_sharp})")
                    continue
            else:
                if not ok:
                    print(status, end="\r", flush=True)
                    continue
                pose = board_pose_summary(cc, ci, board, w, h, f_px)
                if time.monotonic() - t_last < a.interval:
                    reason = "wait"
                elif not is_new(pose, saved_poses, w):
                    reason = "similar pose: move/tilt the board"
                if reason:
                    print(status + f"  ({reason})", end="\r", flush=True)
                    continue
            pose = board_pose_summary(cc, ci, board, w, h, f_px)
            name = f"{a.camera}_{len(rows):03d}.png"
            cv2.imwrite(str(out / name), f.gray)
            saved_poses.append(pose)
            all_corners.append(cc)
            t_last = time.monotonic()
            cov, _ = CH.coverage(all_corners, w, h)
            rows.append({"file": name, "frame_seq": seq, "corners": nc, "markers": nm, "sharpness": round(sharp, 1),
                         "board_cx": round(float(pose[0][0]), 1), "board_cy": round(float(pose[0][1]), 1),
                         "board_size_px": round(pose[1], 1), "tilt_deg_approx": round(pose[2], 1),
                         "coverage_after": round(cov, 3), **{k: v for k, v in f.meta.items() if k != "file"}})
            print(f"\nSAVED {name}: {nc}/{CH.N_CORNERS} corners, sharpness {sharp:.0f}, coverage now {cov * 100:.0f}%")
    except KeyboardInterrupt:
        print("\nstopped")
    finally:
        grab.stop()
    if rows:
        with open(out / "index.csv", "w", newline="") as fh:
            wr = csv.DictWriter(fh, fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
            wr.writeheader()
            wr.writerows(rows)
    cov, grid = CH.coverage(all_corners, w, h)
    nc = [r["corners"] for r in rows]
    print(f"\nDone: {len(rows)} stills, corners per still median {np.median(nc) if nc else 0:.0f} "
          f"(min {min(nc) if nc else 0}), image coverage {cov * 100:.0f}% (6x4 cells; '#' = covered):")
    for row in grid:
        print("   " + " ".join("#" if x else "." for x in row))
    if cov < 0.9:
        print("Coverage < 90 %: add stills with the board near the uncovered cells ('.').")
    if len(rows) < 20:
        print("Fewer than 20 stills: calibration will run but take more for a stable result.")


if __name__ == "__main__":
    main()
