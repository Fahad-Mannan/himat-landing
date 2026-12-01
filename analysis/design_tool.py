#!/usr/bin/env python3
"""Design tool (label: theory; detection limits are SIM PLACEHOLDERS until the Phase 3 bench model exists).

1. Feasible (start height h, start distance R) region for ACQUIRING the guidance tag (ID 0) with the front
   camera: the whole black square must be inside the vertical FOV (pinhole, effective tilt = mount + pitch),
   its foreshortened size must reach the minimum pixel size along both image axes, and the viewing angle
   (tag normal vs line of sight) must not exceed the maximum.
2. Optional descending approach profile: start at (h0, R0), descend linearly to h_app at distance R1 from
   the guidance tag, then level; checks guidance-tag visibility along the path for a pitch band, and
   reports the size-aware handoff margin at the end of the profile.

  analysis/design_tool.py --out results/design_tool [--tilt 37 --pitch -3 3 --px-min 25 --view-max 72]
  analysis/design_tool.py --profile 6 16 3 4 --out results/design_tool

Placeholders (from the sim, optimistic): px_min 30 px (mean edge), view_max 73 deg. Calibrated on the
2026-11-27 coverage-logger validation run (front 960x600, fy 600 px, h 3 m): ID 0 detected in 100 % of
predicted-in-view frames up to 72 deg viewing angle (>= 33 px), 67 % at 72-73 deg, 10-18 % at 73-75 deg
(28-31 px). Along one trajectory, size and angle are correlated, so the two limits are not separable here.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "sim"))
sys.path.insert(0, str(REPO / "analysis"))
from himat_sim import geometry as geo  # noqa: E402
import yaml  # noqa: E402

_CAMS = yaml.safe_load(open(REPO / "sim" / "config" / "default.yaml"))["cameras"]
X_F, Z_F = _CAMS["front"]["mount_xyz_m"][0], _CAMS["front"]["mount_xyz_m"][2]    # measured 2026-11-29
X_D, Z_D = _CAMS["down"]["mount_xyz_m"][0], _CAMS["down"]["mount_xyz_m"][2]


def acquisition(h, R, *, tilt, pitch, vfov=None, fy=None, s_g, x_f=X_F, z_f=Z_F, px_min=30.0, view_max=73.0,
                width=960, height=600, lens=None):
    """Guidance tag centre at horizontal distance R ahead of the vehicle (base_link), vehicle height h.
    Projection of the four black-edge corners (same metric as scripts/coverage.py: all corners inside the image,
    mean edge length in px, viewing angle = tag normal vs line of sight). lens = {fx, fy, cx, cy, D, width, height}
    projects with the REAL calibrated lens (plumb_bob, 2026-11-29); without it, a centred pinhole with fy."""
    hf = h + z_f
    th = math.radians(tilt + pitch)
    zo = np.array([math.cos(th), 0.0, -math.sin(th)])
    xo = np.array([0.0, -1.0, 0.0])
    yo = np.cross(zo, xo)
    X = R - x_f
    pts = np.array([[X + dx, dy, -hf] for dx, dy in ((-s_g / 2, -s_g / 2), (s_g / 2, -s_g / 2),
                                                      (s_g / 2, s_g / 2), (-s_g / 2, s_g / 2))])
    zc = pts @ zo
    if np.any(zc <= 1e-6):
        return False, {"in_view": False, "px_mean": 0.0, "view_deg": 90.0, "range_m": float(np.hypot(X, hf))}
    if lens is not None:
        width, height = lens["width"], lens["height"]
        uv = geo.project_pixels(np.column_stack([pts @ xo, pts @ yo, zc]), lens["fx"], lens["fy"], lens["cx"],
                                lens["cy"], lens.get("D"))
        in_view = bool(np.all((uv[:, 0] >= -0.5) & (uv[:, 0] <= width - 0.5) & (uv[:, 1] >= -0.5)
                              & (uv[:, 1] <= height - 0.5)))
    else:
        uv = np.column_stack([fy * (pts @ xo) / zc + width / 2, fy * (pts @ yo) / zc + height / 2])
        in_view = bool(np.all((uv[:, 0] >= 0) & (uv[:, 0] <= width) & (uv[:, 1] >= 0) & (uv[:, 1] <= height)))
    px = float(np.mean([np.linalg.norm(uv[i] - uv[(i + 1) % 4]) for i in range(4)]))
    rng = float(np.hypot(X, hf))
    view = math.degrees(math.atan2(X, hf))           # tag normal vertical
    ok = in_view and px >= px_min and view <= view_max
    return ok, {"in_view": in_view, "px_mean": px, "view_deg": view, "range_m": rng}


def region(args):
    hs = np.arange(args.h_min, args.h_max + 1e-9, args.h_step)
    Rs = np.arange(args.r_min, args.r_max + 1e-9, args.r_step)
    rows = []
    for h in hs:
        for R in Rs:
            oks = []
            for p in np.linspace(args.pitch[0], args.pitch[1], 5):
                ok, d = acquisition(h, R, tilt=args.tilt, pitch=p, lens=args.lens, s_g=args.s_g,
                                    px_min=args.px_min, view_max=args.view_max)
                oks.append(ok)
            _, d0 = acquisition(h, R, tilt=args.tilt, pitch=0.0, lens=args.lens, s_g=args.s_g,
                                px_min=args.px_min, view_max=args.view_max)
            rows.append({"h_m": round(float(h), 3), "R_m": round(float(R), 3), "feasible_all_pitch": all(oks),
                         "feasible_pitch0": oks[len(oks) // 2], "in_view_pitch0": d0.get("in_view"),
                         "px_mean": round(d0.get("px_mean", 0), 1),
                         "view_deg": round(d0.get("view_deg", 0), 1)})
    return rows


def profile(args):
    h0, R0, h1, R1 = args.profile
    out = []
    for R in np.arange(R0, 0.5, -0.1):
        h = h0 if R >= R0 else (h1 + (h0 - h1) * (R - R1) / (R0 - R1) if R > R1 else h1)
        oks = [acquisition(h, R, tilt=args.tilt, pitch=p, lens=args.lens, s_g=args.s_g,
                           px_min=args.px_min, view_max=args.view_max)[0] for p in np.linspace(*args.pitch, 5)]
        out.append({"R_to_guidance_m": round(float(R), 2), "h_m": round(float(h), 3), "visible_all_pitch": all(oks)})
    full = geo.feasibility_full_tag(h=h1, beta_d_deg=args.beta_d, alpha_f_deg=args.vfov, theta_deg=args.tilt,
                                    alpha_near_deg=args.alpha_near, alpha_far_deg=args.alpha_far,
                                    L_par=args.L_par, R_acq=R0, s_landing=args.s_l, s_guidance=args.s_g,
                                    x_down=X_D, z_down=Z_D, x_front=X_F, z_front=Z_F)
    return out, full


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tilt", type=float, default=37.0)
    ap.add_argument("--pitch", type=float, nargs=2, default=[-3.0, 3.0], help="pitch band (nose-down +) [deg]")
    from certify_nominal import camera_inputs                 # true edge angles + real lens from sim/config/default.yaml
    ci = camera_inputs()
    ap.add_argument("--vfov", type=float, default=ci["front_vfov_deg"], help="front VFOV [deg] (true, default: config)")
    ap.add_argument("--alpha-near", type=float, default=ci["alpha_near_deg"], help="front near (bottom) half-angle [deg]")
    ap.add_argument("--alpha-far", type=float, default=ci["alpha_far_deg"], help="front far (top) half-angle [deg]")
    ap.add_argument("--s-g", type=float, default=0.75)
    ap.add_argument("--s-l", type=float, default=0.169)
    ap.add_argument("--beta-d", type=float, default=ci["beta_d_deg"], help="down forward half-angle [deg] (true, default: config)")
    ap.add_argument("--L-par", type=float, default=-0.65)
    ap.add_argument("--px-min", type=float, default=30.0, help="PLACEHOLDER (sim): mean edge length [px]")
    ap.add_argument("--view-max", type=float, default=73.0, help="PLACEHOLDER (sim) [deg]")
    ap.add_argument("--h-min", type=float, default=1.0)
    ap.add_argument("--h-max", type=float, default=10.0)
    ap.add_argument("--h-step", type=float, default=0.25)
    ap.add_argument("--r-min", type=float, default=1.0)
    ap.add_argument("--r-max", type=float, default=25.0)
    ap.add_argument("--r-step", type=float, default=0.25)
    ap.add_argument("--profile", type=float, nargs=4, metavar=("H0", "R0", "H1", "R1"), default=None)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    a.lens = ci["front_lens"]
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    rows = region(a)
    with open(out / "acquisition_region.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    # per height: feasible distance interval (all pitches)
    summ = {"label": "theory (sim placeholder detection limits; real calibrated lens)",
            "inputs": {k: v for k, v in vars(a).items() if k not in ("out", "lens")}, "front_lens": a.lens,
            "feasible_R_interval_by_h": {}}
    for h in sorted({r["h_m"] for r in rows}):
        Rf = [r["R_m"] for r in rows if r["h_m"] == h and r["feasible_all_pitch"]]
        summ["feasible_R_interval_by_h"][f"{h:g}"] = [min(Rf), max(Rf)] if Rf else None
    if a.profile:
        prof, full = profile(a)
        summ["profile"] = {"h0_R0_h1_R1": a.profile, "all_visible": all(p["visible_all_pitch"] for p in prof
                                                                         if p["R_to_guidance_m"] >= 1.5),
                           "first_invisible_R_m": next((p["R_to_guidance_m"] for p in prof if not p["visible_all_pitch"]), None),
                           "handoff_full_tag_at_h1": full}
        with open(out / "profile.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(prof[0].keys()))
            w.writeheader()
            w.writerows(prof)
    (out / "summary.json").write_text(json.dumps(summ, indent=1))
    print(json.dumps(summ, indent=1)[:3000])


if __name__ == "__main__":
    main()
