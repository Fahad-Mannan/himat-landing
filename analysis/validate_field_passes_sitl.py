#!/usr/bin/env python3
"""Validate analysis/field_passes.py against Gazebo ground truth on SITL shadow runs (label ArduPilot-SITL).

  python analysis/validate_field_passes_sitl.py --runs data/runs/shadow_passes --out results/field_passes_validation

Shadow runs (scripts/run_once.py --field-app-shadow): the ROS stack flies; the field app observes the same images in
OBSERVE mode and writes the field logs (field_app_shadow/). For every pass found by field_passes.py, compares the
analysis' quantities with ground truth at the same instants (app time -> sim time via the event stamps):
height (base_link above the tag plane), along-track position, heading offset from the approach, effective front tilt
(coverage.csv theta_eff_deg over the last 0.2 s), vehicle pitch at the first down detection.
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

sys.path.insert(0, str(Path(__file__).resolve().parent))
import field_passes as F  # noqa: E402


def quat_yaw(qx, qy, qz, qw):
    return math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))


def gt_pitch_cov(run, ts):
    """Ground-truth pitch (nose-down +) from the coverage logger's down-camera row nearest ts."""
    c = [r for r in csv.DictReader(open(run / "coverage.csv")) if r["camera"] == "down"]
    t = np.array([float(r["t"]) for r in c])
    i = int(np.argmin(np.abs(t - ts)))
    return round(float(c[i]["pitch_down_deg"]), 2)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    rows = []
    for run in sorted(p for p in Path(a.runs).iterdir() if (p / "field_app_shadow").is_dir()):
        app = run / "field_app_shadow"
        meta, wd, lay, cams = F.world(app)
        man = yaml.safe_load(open(wd / "manifest.yaml"))
        tags = {t["id"]: np.array(t["pose"][:3], float) for t in man["derived"]["tags"]}
        ev = [json.loads(x) for x in open(app / "events.jsonl")]
        off = float(np.median([e["t_sim"] - e["t_app"] for e in ev if "t_sim" in e and "t_app" in e]))
        gt = np.array([[float(r[k]) for k in ("t", "x", "y", "z", "qx", "qy", "qz", "qw")]
                       for r in csv.DictReader(open(run / "gt.csv"))])
        cov = [r for r in csv.DictReader(open(run / "coverage.csv")) if r["camera"] == "front"]
        cov_t = np.array([float(r["t"]) for r in cov])
        cov_th = np.array([float(r["theta_eff_deg"]) for r in cov])
        a_ = float(lay["approach_yaw_enu_rad"])
        u = np.array([math.cos(a_), math.sin(a_)])
        L = tags[1]
        obs = F.load_obs(app)
        for p in F.passes(obs, lay, cams, events=ev):
            if "t_last_front_id0" not in p:
                continue

            def gt_at(t_app):
                ts = t_app + off
                i = min(int(np.searchsorted(gt[:, 0], ts)), len(gt) - 1)
                return ts, gt[i]
            ts_d, gd = gt_at(p["t_first_down_id1"])
            ts_f, gf = gt_at(p["t_last_front_id0"])
            yaw_true = math.degrees(quat_yaw(*gd[4:8]) - a_)
            # same window as the analysis (last 3 front detections ~ last 0.2 s at 15 Hz), at the endpoint
            th_true = float(np.median(cov_th[(cov_t >= ts_f - 0.2) & (cov_t <= ts_f + 0.01)])) if len(cov_t) else None
            rows.append({"label": "ArduPilot-SITL", "run": run.name,
                         "h_first_down_analysis_m": p["h_tag_at_first_down_m"],
                         "h_first_down_true_m": round(float(gd[3] - L[2]), 3),
                         "s_first_down_analysis_m": p["s_first_down_m"],
                         "s_first_down_true_m": round(float(np.dot(gd[1:3] - L[:2], u)), 3),
                         "s_last_front_analysis_m": p["s_last_front_m"],
                         "s_last_front_true_m": round(float(np.dot(gf[1:3] - L[:2], u)), 3),
                         "heading_offset_analysis_deg": p.get("heading_offset_deg"),
                         "heading_offset_true_deg": round((yaw_true + 180) % 360 - 180, 1),
                         "theta_eff_analysis_deg": p["theta_eff_deg"],
                         "theta_eff_true_deg": None if th_true is None else round(th_true, 2),
                         "observed_overlap_m": p["observed_overlap_m"],
                         "pred_m_full_at_flown_m": p["pred_m_full_at_flown_m"],
                         "pred_overlap_projected_m": p["pred_overlap_projected_m"],
                         "pitch_down_at_first_down_analysis_deg": p.get("pitch_down_at_first_down_deg"),
                         "pitch_down_at_first_down_true_deg": gt_pitch_cov(run, ts_d),
                         "pred_overlap_projected_endpoint_attitude_m": p.get("pred_overlap_projected_endpoint_attitude_m")})
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    if rows:
        with open(out / "validation.csv", "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
    for r in rows:
        print(r)


if __name__ == "__main__":
    main()
