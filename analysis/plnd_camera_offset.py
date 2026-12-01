#!/usr/bin/env python3
"""Sensitivity of the PLND baseline outcomes to the reference point (label ArduPilot-SITL; post-review check, no new runs).

ArduPilot precision landing steers the camera (PLND_CAM_POS), not the vehicle origin, over the target. The paper
measures touchdown error at the vehicle origin. This script recomputes each PLND run's error at the camera's
horizontal position, using the PLND_CAM_POS that run actually used (dataflash PARM) and the ground-truth yaw at
touchdown.

  python analysis/plnd_camera_offset.py --batches ~/himat/data/batches --out results/plnd_camera_offset_sensitivity
Inputs per run: summary.json metrics.touchdown_err_xy_m (world ENU, vehicle origin minus landing-tag centre),
metrics.touchdown_t, batch.csv touchdown_err_m (origin error as counted in the paper), gt.csv (world pose; quaternion), sitl/logs/00000001.BIN (PLND_CAM_POS_X/Y, PLND_LAND_OFS_X/Y).
"""
import argparse, csv, glob, json, math, os
from pymavlink import mavutil

CELLS = [("earlier design, h_land 0.4 m", "G1", "a_main_certified_G1"), ("earlier design, h_land 0.4 m", "G2", "A_main_certified_G2"),
         ("field design, blind LAND 0.8 m", "G1", "FD_main_G1_core"), ("field design, blind LAND 0.8 m", "G1", "FD_main_G1_rest"),
         ("field design, blind LAND 0.8 m", "G2", "FD_main_G2")]


def params(binf, names):
    m = mavutil.mavlink_connection(binf)
    out = {}
    while True:
        x = m.recv_match(type="PARM")
        if x is None:
            break
        if x.Name in names:
            out[x.Name] = float(x.Value)
    return out


def yaw_at(gt, t):
    rows = list(csv.DictReader(open(gt)))
    r = min(rows, key=lambda r: abs(float(r["t"]) - t))
    qx, qy, qz, qw = (float(r[k]) for k in ("qx", "qy", "qz", "qw"))
    return math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--batches", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    B = os.path.expanduser(a.batches)
    names = {"PLND_CAM_POS_X", "PLND_CAM_POS_Y", "PLND_LAND_OFS_X", "PLND_LAND_OFS_Y"}
    rows = []
    for design, gps, b in CELLS:
        for r in csv.DictReader(open(f"{B}/{b}/batch.csv")):
            if "plnd" not in r["variant"]:
                continue
            d = glob.glob(f"{B}/{b}/runs/{r['run_id']}")
            d = d[0] if d else sorted(glob.glob(f"{B}/{b}/runs/{r['variant']}_{gps}_s{int(r['seed']):04d}_*"))[0]
            m = json.load(open(d + "/summary.json"))["metrics"]
            p = params(d + "/sitl/logs/00000001.BIN", names)
            ex, ey = m["touchdown_err_xy_m"]
            yaw = yaw_at(d + "/gt.csv", m["touchdown_t"])
            cx, cy = p["PLND_CAM_POS_X"], -p["PLND_CAM_POS_Y"]          # FRD -> FLU (horizontal)
            wx = math.cos(yaw) * cx - math.sin(yaw) * cy
            wy = math.sin(yaw) * cx + math.cos(yaw) * cy
            e0 = float(r["touchdown_err_m"])           # the value the paper counts (unrounded)
            e1 = math.hypot(ex + wx, ey + wy)
            rows.append({"design": design, "gps": gps, "batch": b, "variant": r["variant"], "seed": r["seed"],
                         "err_origin_m": round(e0, 6), "err_camera_m": round(e1, 6),
                         "batch_touchdown_err_m": r["touchdown_err_m"], "plnd_cam_pos_x": p["PLND_CAM_POS_X"],
                         "plnd_cam_pos_y": p["PLND_CAM_POS_Y"], "plnd_land_ofs_x": p.get("PLND_LAND_OFS_X"),
                         "plnd_land_ofs_y": p.get("PLND_LAND_OFS_Y")})
    os.makedirs(a.out, exist_ok=True)
    with open(f"{a.out}/per_run.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    summ = []
    for key in sorted({(r["design"], r["gps"], r["variant"]) for r in rows}):
        rr = [r for r in rows if (r["design"], r["gps"], r["variant"]) == key]
        c = lambda k, th: sum(r[k] <= th for r in rr)
        summ.append({"design": key[0], "gps": key[1], "variant": key[2], "n": len(rr),
                     "le_0.10_origin": c("err_origin_m", 0.10), "le_0.10_camera": c("err_camera_m", 0.10),
                     "le_0.30_origin": c("err_origin_m", 0.30), "le_0.30_camera": c("err_camera_m", 0.30),
                     "gt_1m_origin": sum(r["err_origin_m"] > 1 for r in rr), "gt_1m_camera": sum(r["err_camera_m"] > 1 for r in rr),
                     "median_origin_m": sorted(r["err_origin_m"] for r in rr)[len(rr) // 2],
                     "cam_pos_xy_frd": sorted({(r["plnd_cam_pos_x"], r["plnd_cam_pos_y"]) for r in rr}),
                     "land_ofs_xy": sorted({(r["plnd_land_ofs_x"], r["plnd_land_ofs_y"]) for r in rr})})
    json.dump({"label": "ArduPilot-SITL (post-review sensitivity check)", "cells": summ}, open(f"{a.out}/summary.json", "w"), indent=1)
    for s in summ:
        print(s)


if __name__ == "__main__":
    main()
