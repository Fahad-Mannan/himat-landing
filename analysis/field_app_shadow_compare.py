#!/usr/bin/env python3
"""Per-frame comparison of the field-app localizer and the ROS localizer on the SAME Gazebo images
(run made with scripts/run_once.py --field-app-shadow: ROS stack flies, field app observes; label ArduPilot-SITL).

  analysis/field_app_shadow_compare.py --run data/runs/<run_id> --out results/field_app_sitl/shadow

Frames are matched per (camera, tag) on sim time. The app logs image times on its own monotonic clock; they are
mapped to sim time with the median (t_sim - t_app) of its events (both stamped at emission). Per matched frame:
  dt_img_s        app image time (mapped) - ROS image stamp: the app's image-timestamp error (+ mapping jitter)
  d_range_m       app - ROS range, camera to tag (same pixels: localizer only, no pose involved)
  err_rel_ros_m / err_rel_app_m
                  horizontal error of the tag position relative to the vehicle (level ENU, tag - vehicle) vs
                  Gazebo ground truth at the ROS image stamp. ROS relative vector = p_local - controller pose
                  (state.csv, interpolated); app = its own p_rel. Includes pose source and timing for each side.
Outputs frames.csv and summary.json.
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np
import yaml

LABEL = "ArduPilot-SITL"


def interp(t, T, V):
    return np.array([np.interp(t, T, V[:, i]) for i in range(V.shape[1])])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--max-dt", type=float, default=0.034, help="max |dt| for a frame match [s] (half a 15 Hz frame)")
    a = ap.parse_args()
    run = Path(a.run)
    app_dir = run / "field_app_shadow"
    meta = json.loads((run / "summary.json").read_text()) if (run / "summary.json").exists() else {}
    ev = [json.loads(x) for x in open(app_dir / "events.jsonl")]
    off = np.array([e["t_sim"] - e["t_app"] for e in ev if "t_sim" in e and "t_app" in e])
    t_off = float(np.median(off))
    # world: tag positions (Gazebo), from the run's generated world manifest
    wname = f"run_{meta.get('variant', 'hard_switch')}_s{int(meta.get('seed', 0)):04d}"
    man_p = Path(__file__).resolve().parents[1] / "sim" / "generated" / wname / "manifest.yaml"
    tags = {t["id"]: np.array(t["pose"][:3], float) for t in yaml.safe_load(open(man_p))["derived"]["tags"]}
    gt = np.array([[float(r[k]) for k in ("t", "x", "y", "z")] for r in csv.DictReader(open(run / "gt.csv"))])
    st = [r for r in csv.DictReader(open(run / "state.csv"))]
    st_t = np.array([float(r["t"]) for r in st])
    st_p = np.array([[float(r["x"]), float(r["y"])] for r in st])
    ros = {}
    for r in csv.DictReader(open(run / "tags.csv")):
        ros.setdefault((r["camera"], int(r["tag_id"])), []).append(
            (float(r["t"]), float(r["range_m"]), np.array([float(r["x"]), float(r["y"])])))
    rows = []
    for r in csv.DictReader(open(app_dir / "obs.csv")):
        key = (r["camera"], int(r["tag_id"]))
        if key not in ros:
            continue
        ts = float(r["t"]) + t_off
        cand = ros[key]
        j = int(np.argmin([abs(c[0] - ts) for c in cand]))
        t_ros, rng_ros, pl_ros = cand[j]
        if abs(t_ros - ts) > a.max_dt:
            continue
        true_rel = tags[key[1]][:2] - interp(t_ros, gt[:, 0], gt[:, 1:3])
        ros_rel = pl_ros - interp(t_ros, st_t, st_p) if st_t[0] <= t_ros <= st_t[-1] else None
        app_rel = np.array(json.loads(r["p_rel"]))[:2]
        rows.append({"label": LABEL, "camera": key[0], "tag_id": key[1], "t_ros": round(t_ros, 4),
                     "dt_img_s": round(ts - t_ros, 4), "range_ros_m": round(rng_ros, 4),
                     "range_app_m": round(float(r["range"]), 4), "d_range_m": round(float(r["range"]) - rng_ros, 4),
                     "err_rel_ros_m": None if ros_rel is None else round(float(np.linalg.norm(ros_rel - true_rel)), 4),
                     "err_rel_app_m": round(float(np.linalg.norm(app_rel - true_rel)), 4),
                     "d_rel_app_ros_m": None if ros_rel is None else round(float(np.linalg.norm(app_rel - ros_rel)), 4),
                     "pose_dt_app_s": float(r["pose_dt_s"])})
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    with open(out / "frames.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

    def stats(key, sel):
        v = np.array([r[key] for r in rows if sel(r) and r[key] is not None], float)
        if not len(v):
            return None
        return {"n": int(len(v)), "median": round(float(np.median(v)), 4), "p90_abs": round(float(np.percentile(np.abs(v), 90)), 4),
                "mean": round(float(np.mean(v)), 4)}
    summ = {"label": LABEL, "run": run.name, "t_app_to_sim_offset_s": round(t_off, 4),
            "offset_spread_s_p5_p95": [round(float(np.percentile(off, 5) - t_off), 4), round(float(np.percentile(off, 95) - t_off), 4)],
            "n_app_obs": sum(1 for _ in open(app_dir / "obs.csv")) - 1, "n_matched": len(rows)}
    for cam, tid in (("front", 0), ("down", 1)):
        sel = (lambda c, i: (lambda r: r["camera"] == c and r["tag_id"] == i))(cam, tid)
        summ[f"{cam}_id{tid}"] = {k: stats(k, sel) for k in ("dt_img_s", "d_range_m", "err_rel_ros_m", "err_rel_app_m",
                                                             "d_rel_app_ros_m")}
    (out / "summary.json").write_text(json.dumps(summ, indent=1))
    print(json.dumps(summ, indent=1))


if __name__ == "__main__":
    main()
