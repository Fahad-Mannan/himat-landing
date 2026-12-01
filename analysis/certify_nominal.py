#!/usr/bin/env python3
"""Choose the certified nominal (decision 2026-11-27, night): size-aware certificate (feasibility_full_tag).

Constraints (Fahad):
  C1  m_full(h_app, theta_eff) >= +0.20 m for every theta_eff in [mount - 3, mount + 3] deg (pilot pitch band)
  C2  guidance tag acquirable at the start: full-tag theta_max condition (mount + 3 <= theta_max_full at R_start)
      AND the design tool's placeholder pixel / view limits (analysis/design_tool.acquisition, mean edge >= 30 px,
      view <= 73 deg) for every pitch in [-3, +3]
  C3  start distance R_start >= 8 m from the guidance tag; h_app preferred in [3, 4] m
Inputs: one-pad layout L_par = -0.65 m, tags 0.169 / 0.75 m, cameras from sim/config/default.yaml (pinhole),
lever arms from sim/config/default.yaml (measured 2026-11-29: down (-0.02, 0.02, -0.17), front (0.20, 0, -0.075) m).
  analysis/certify_nominal.py --out results/certified_nominal
"""
from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "sim"))
sys.path.insert(0, str(REPO / "analysis"))
from himat_sim import geometry as geo  # noqa: E402
from design_tool import acquisition  # noqa: E402

import yaml  # noqa: E402


def camera_inputs(profile="campaign"):
    """Certificate inputs from sim/config/default.yaml (same code path as the world generator).
    Calibrated cameras (2026-11-29): TRUE edge half-angles (undistorted with K, D, real cx, cy) and the real front
    lens for the acquisition check. Mounting per config image axes: down image right = travel (forward edge = right),
    front image bottom = towards the vehicle (near edge), top = far edge."""
    cfg = yaml.safe_load(open(REPO / "sim" / "config" / "default.yaml"))
    cams = {}
    for name in ("down", "front"):
        c, p = cfg["cameras"][name], cfg["render_profiles"][profile][name]
        if c["intrinsics_source"] == "calibration":
            cams[name] = geo.calibrated_intrinsics(yaml.safe_load(open(REPO / c["calibration_file"])), p["width"],
                                                   p["height"], render="K")
        else:
            cams[name] = geo.pinhole_intrinsics(c, p["width"], p["height"])
            cams[name]["D"] = None
        cams[name]["source"] = c["intrinsics_source"] + (f" {c['calibration_file']}" if c.get("calibration_file") else "")
    d, f = cams["down"]["half_deg"], cams["front"]["half_deg"]
    fr = cams["front"]
    return {"beta_d_deg": d["right"], "beta_d_rear_deg": d["left"], "alpha_near_deg": f["bottom"], "alpha_far_deg": f["top"],
            "front_vfov_deg": fr["vfov_deg"], "down_hfov_deg": cams["down"]["hfov_deg"],
            "front_lens": {k: (float(fr[k]) if k != "D" else (None if fr["D"] is None else [float(x) for x in fr["D"]]))
                           for k in ("fx", "fy", "cx", "cy", "D", "width", "height")},
            "cams": cams}


CI = camera_inputs()
S_L, S_G, L_PAR = 0.169, 0.75, -0.65
_CFG = yaml.safe_load(open(REPO / "sim" / "config" / "default.yaml"))
_MD, _MF = _CFG["cameras"]["down"]["mount_xyz_m"], _CFG["cameras"]["front"]["mount_xyz_m"]
LEV = dict(x_down=_MD[0], z_down=_MD[2], x_front=_MF[0], z_front=_MF[2])   # lever arms from config (measured 2026-11-29)
R_MIN = 7.0          # C3 (Fahad 2026-11-29: R_start >= 7 m)


def _full(h, theta, R, conservative=False):
    if conservative:   # either camera mounted the other way round: the smaller half-angle on every side
        b = min(CI["beta_d_deg"], CI["beta_d_rear_deg"])
        an = af = min(CI["alpha_near_deg"], CI["alpha_far_deg"])
    else:
        b, an, af = CI["beta_d_deg"], CI["alpha_near_deg"], CI["alpha_far_deg"]
    return geo.feasibility_full_tag(h, b, CI["front_vfov_deg"], theta, L_PAR, R, S_L, S_G, alpha_near_deg=an,
                                    alpha_far_deg=af, **LEV)


def evaluate(mount, h, R, band=3.0, m_req=0.20):
    m_lo, m_hi, m_nom = _full(h, mount - band, R), _full(h, mount + band, R), _full(h, mount, R)
    c1 = m_lo["overlap_margin_full_tag_m"] >= m_req
    c2a = mount + band <= m_hi["theta_max_full_tag_deg"]
    acq = [acquisition(h, R, tilt=mount, pitch=p, lens=CI["front_lens"], s_g=S_G, x_f=LEV["x_front"], z_f=LEV["z_front"])
           for p in np.linspace(-band, band, 7)]
    c2b = all(a[0] for a in acq)
    k_lo, k_hi = _full(h, mount - band, R, True), _full(h, mount + band, R, True)
    cons = k_lo["overlap_margin_full_tag_m"] >= m_req and mount + band <= k_hi["theta_max_full_tag_deg"] and c2b
    return {"mount_deg": round(float(mount), 2), "h_app_m": round(float(h), 3), "R_start_to_guidance_m": round(float(R), 2),
            "m_full_nominal_m": m_nom["overlap_margin_full_tag_m"],
            "m_full_at_mount_minus_band_m": m_lo["overlap_margin_full_tag_m"],
            "theta_min_full_deg": m_nom["theta_min_full_tag_deg"], "theta_max_full_deg": m_nom["theta_max_full_tag_deg"],
            "slack_theta_max_deg": round(m_hi["theta_max_full_tag_deg"] - (mount + band), 3),
            "acq_px_mean_min": round(min(a[1]["px_mean"] for a in acq), 1),
            "acq_view_deg_max": round(max(a[1]["view_deg"] for a in acq), 1),
            "C1_margin": c1, "C2_theta_max": c2a, "C2_pixel_view": c2b, "C3_R": R >= R_MIN - 1e-9,
            "feasible": c1 and c2a and c2b and R >= R_MIN - 1e-9,
            "feasible_conservative_mounting": cons and R >= R_MIN - 1e-9,
            "m_full_at_mount_minus_band_conservative_m": k_lo["overlap_margin_full_tag_m"]}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    rows = [evaluate(float(t), float(h), float(R)) for t in np.arange(35, 56.01, 0.5)
            for h in np.arange(3.0, 4.01, 0.25) for R in np.arange(R_MIN, 14.01, 0.25)]
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    with open(out / "grid.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    feas = [r for r in rows if r["feasible"]]
    summ = {"label": "theory (size-aware certificate, true edge angles of the calibrated lenses (bench); "
                     "sim placeholder detection limits px_min 30, view_max 73 deg)",
            "camera_inputs": {k: (round(v, 4) if isinstance(v, float) else v) for k, v in CI.items() if k != "cams"},
            "sources": {k: CI["cams"][k]["source"] for k in CI["cams"]}, "R_min_m": R_MIN,
            "n_grid": len(rows),
            "n_feasible": len(feas), "by_h": {}}
    for h in sorted({r["h_app_m"] for r in rows}):
        fh = [r for r in feas if r["h_app_m"] == h]
        summ["by_h"][f"{h:g}"] = None if not fh else {
            "mount_range_deg": [min(r["mount_deg"] for r in fh), max(r["mount_deg"] for r in fh)],
            "R_range_m": [min(r["R_start_to_guidance_m"] for r in fh), max(r["R_start_to_guidance_m"] for r in fh)]}
    (out / "summary.json").write_text(json.dumps(summ, indent=1))
    print(json.dumps(summ, indent=1))


if __name__ == "__main__":
    main()
