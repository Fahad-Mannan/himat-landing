#!/usr/bin/env python3
"""h_land from a lateral-error budget (label ArduPilot-SITL error data + bench camera geometry), decision 2026-11-29.

For every ground-truth sample during DESCEND (base_link 0.4-1.0 m above the landing tag), the down-camera height that
keeps the FULL landing tag (black edge s = 0.169 m, yaw error up to +/-5 deg) inside the down view:
  cross-track:  |e_cross + lever_cross| + r_tag <= h_c * tan(a_short - |roll|)
  along-track:  |e_along + lever_along| + r_tag <= h_c * tan(a_long - |pitch|)
with the true edge half-angles of the calibrated down lens (smaller side of each axis: a_long = 22.22 deg,
a_short = 16.32 deg), r_tag = s/2 (cos 5 + sin 5), lever = measured down-camera offset (-0.02, +0.02) m,
e = base_link minus tag centre (ground truth), roll/pitch from ground truth. h_req = the larger of the two;
then h_land (base_link above ground) = p95(h_req) + camera height below base_link (0.17 m) + tag thickness (0.008 m).
Approach heading 0 (north) in these runs: along = world y, cross = world x; yaw from ground truth is used to rotate.

  python analysis/h_land_budget.py --out results/h_land_budget
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
B = REPO / "data" / "batches"
SETS = [("A_main_certified_G2", "G2", ("hard_switch", "perception_aware", "small_only")),
        ("a_main_certified_G1", "G1", ("hard_switch", "perception_aware", "small_only")),
        ("C_ref_gps_G1", "G1", ("hard_switch", "perception_aware"))]
A_LONG, A_SHORT = 22.217, 16.321          # deg, smaller side of each axis (sim/config/calib/down_b0445_1456x1088.yaml)
S_TAG, YAW_ERR = 0.169, 5.0
LEVER = np.array([-0.02, 0.02])           # down camera in base_link (x fwd, y left) [m]
Z_CAM, T_TAG = 0.17, 0.008


def rpy(qx, qy, qz, qw):
    roll = math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
    pitch = math.asin(max(-1, min(1, 2 * (qw * qy - qz * qx))))
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return roll, pitch, yaw


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    r_tag = S_TAG / 2 * (math.cos(math.radians(YAW_ERR)) + math.sin(math.radians(YAW_ERR)))
    summ = {"label": "ArduPilot-SITL errors + bench lens", "inputs": {"a_long_deg": A_LONG, "a_short_deg": A_SHORT,
            "tag_m": S_TAG, "yaw_err_deg": YAW_ERR, "r_tag_m": round(r_tag, 4), "lever_xy_m": LEVER.tolist(),
            "camera_below_base_link_m": Z_CAM, "tag_thickness_m": T_TAG}, "by_level": {}}
    rows = []
    for b, g, vs in SETS:
        for r in csv.DictReader(open(B / b / "batch.csv")):
            if r["variant"] not in vs:
                continue
            d = B / b / "runs" / r["run_id"]
            st = list(csv.DictReader(open(d / "state.csv")))
            T = np.array([float(x["t"]) for x in st])
            S = np.array([x["state"] for x in st])
            if not (S == "DESCEND").any():
                continue
            t0, t1 = T[S == "DESCEND"].min(), T[S == "DESCEND"].max()
            for x in csv.DictReader(open(d / "gt.csv")):
                t, z = float(x["t"]), float(x["z"])
                if not (t0 <= t <= t1 and 0.4 <= z <= 1.0):
                    continue
                ro, pi, ya = rpy(*(float(x[k]) for k in ("qx", "qy", "qz", "qw")))
                c, s_ = math.cos(ya), math.sin(ya)
                e_w = np.array([float(x["x"]), float(x["y"])])                 # base_link - tag (tag at origin)
                e_b = np.array([c * e_w[0] + s_ * e_w[1], -s_ * e_w[0] + c * e_w[1]]) + LEVER   # camera - tag, body axes
                h_al = (abs(e_b[0]) + r_tag) / math.tan(math.radians(A_LONG) - abs(pi))
                h_cr = (abs(e_b[1]) + r_tag) / math.tan(math.radians(A_SHORT) - abs(ro))
                rows.append((g, f"{b}/{r['run_id']}", r["variant"], max(h_al, h_cr), float(np.hypot(*e_w)), z))
    for g in ("G1", "G2"):
        h = np.array([x[3] for x in rows if x[0] == g])
        e = np.array([x[4] for x in rows if x[0] == g])
        p95 = float(np.percentile(h, 95))
        summ["by_level"][g] = {"n_samples": int(len(h)), "n_runs": len({(x[1], x[2]) for x in rows if x[0] == g}),
                               "horiz_err_p50_p95_m": [round(float(np.percentile(e, 50)), 4), round(float(np.percentile(e, 95)), 4)],
                               "h_cam_req_p50_p95_m": [round(float(np.percentile(h, 50)), 3), round(p95, 3)],
                               "h_land_base_link_m": round(p95 + Z_CAM + T_TAG, 3),
                               "frac_full_tag_in_view_at_h_land": {f"{hl:.2f}": round(float(np.mean(h <= hl - Z_CAM - T_TAG)), 3)
                                                                    for hl in (0.40, 0.60, 0.70, 0.80, 0.90, 0.95)}}
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    (out / "summary.json").write_text(json.dumps(summ, indent=1))
    print(json.dumps(summ, indent=1))


if __name__ == "__main__":
    main()
