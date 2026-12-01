#!/usr/bin/env python3
"""Tag check from bench_detect output folders (label bench): detection rate, range, decision margin and the tag's
in-plane rotation, to confirm the tags are laid out as in layout.yaml ("top" of each tag = direction of travel,
i.e. pointing AWAY from the approaching drone, towards / beyond the guidance tag).

  python3 field/tools/tag_check.py ~/himat/data/bench/<folder> [<folder> ...] \
      [--world-dir ~/himat/field/pad/field_design]

Rotation = direction of the tag's top edge in the IMAGE, from the detector corners (AprilRobotics order lb, rb, rt,
lt; top = mid(lt, rt) - mid(lb, rb)): 0 deg = image up, +90 = image right, -90 = image left, 180 = image down.
Expected with the drone's nose along the approach (layout.yaml yaw_deg 0):
  front camera: travel = away from the camera = image UP   -> ~0 deg
  down camera:  travel = body +x = image RIGHT              -> ~+90 deg
Range = |camera -> tag| from PnP with the real lens (cameras.yaml real_lens) and the field tag sizes (layout.yaml).
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
EXPECTED_ROT = {"front": 0.0, "down": 90.0}


def top_angle_deg(corners):
    """corners: 4x2 image points lb, rb, rt, lt -> direction of the tag top in the image (0 = up, +90 = right)."""
    c = np.asarray(corners, float).reshape(4, 2)
    v = (c[2] + c[3]) / 2 - (c[0] + c[1]) / 2
    return math.degrees(math.atan2(v[0], -v[1]))


def ang_diff(a, b):
    return (a - b + 180.0) % 360.0 - 180.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("folders", nargs="+")
    ap.add_argument("--world-dir", default=str(Path(__file__).resolve().parents[1] / "pad" / "field_design"))
    ap.add_argument("--tol-deg", type=float, default=30.0, help="rotation tolerance for the OK verdict")
    a = ap.parse_args()
    wd = Path(a.world_dir).expanduser()
    lay = yaml.safe_load(open(wd / "layout.yaml"))
    cams = yaml.safe_load(open(wd / "cameras.yaml"))
    sizes = {int(lay[r]["id"]): float(lay[r]["black_edge_m"]) for r in ("guidance", "landing")}
    try:
        from himat_field.localizer import tag_pose_cam
    except Exception as e:                                       # noqa: BLE001
        tag_pose_cam = None
        print(f"(range not available: {e!r})")
    print(f"tag sizes from {wd / 'layout.yaml'}: {sizes}")
    for folder in a.folders:
        d = Path(folder).expanduser()
        summ = json.loads((d / "summary.json").read_text())
        for cam, s in summ.items():
            if s.get("error") and "n_processed" not in s:
                print(f"\n{d.name} [{cam}] ERROR {s['error']}")
                continue
            backend = (s.get("detector") or {}).get("backend")
            st = (s.get("detector") or {}).get("settings", {})
            print(f"\n{d.name} [{cam}] {s['n_processed']} frames at {s['processed_rate_hz']} Hz, backend {backend}, "
                  f"decimate {st.get('decimate')}, threads {st.get('threads')}")
            if backend and "pupil" in backend:
                print("  note: rotation convention verified for the AprilRobotics wrapper (Pi default) only")
            rl = (cams.get(cam) or {}).get("real_lens") or {}
            K, D = rl.get("calib_K"), rl.get("calib_D")
            rows = list(csv.DictReader(open(d / f"dets_{cam}.csv"))) if (d / f"dets_{cam}.csv").exists() else []
            for tid in sorted({int(r["id"]) for r in rows}):
                rr = [r for r in rows if int(r["id"]) == tid]
                frames = len({r["seq"] for r in rr})
                rot = np.array([top_angle_deg([float(x) for x in r["corners"].split()]) for r in rr])
                rot_med = math.degrees(math.atan2(np.median(np.sin(np.radians(rot))), np.median(np.cos(np.radians(rot)))))
                m = np.array([float(r["decision_margin"]) for r in rr])
                rng = []
                if tag_pose_cam is not None and K and tid in sizes:
                    for r in rr:
                        c = np.array([float(x) for x in r["corners"].split()]).reshape(4, 2)
                        p = tag_pose_cam(c, K, D, sizes[tid])
                        if p is not None:
                            rng.append(float(np.linalg.norm(p[0])))
                exp = EXPECTED_ROT.get(cam)
                verdict = "" if exp is None else (
                    f"expected ~{exp:+.0f} -> {'OK' if abs(ang_diff(rot_med, exp)) <= a.tol_deg else 'CHECK THE TAG / DRONE HEADING'}")
                print(f"  ID {tid}: detected in {frames}/{s['n_processed']} frames ({100 * frames / max(s['n_processed'], 1):.0f} %), "
                      f"range median {np.median(rng):.2f} m" if rng else f"  ID {tid}: detected in {frames}/{s['n_processed']} frames",
                      end="")
                print(f", margin median {np.median(m):.0f} (p5 {np.percentile(m, 5):.0f}), px median "
                      f"{np.median([float(r['px_mean']) for r in rr]):.0f}, top-edge rotation {rot_med:+.0f} deg "
                      f"(spread {np.percentile(rot, 95) - np.percentile(rot, 5):.0f}) {verdict}")


if __name__ == "__main__":
    main()
