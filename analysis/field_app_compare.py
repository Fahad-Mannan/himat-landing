#!/usr/bin/env python3
"""Field app (ROS-free, field/himat_field/app.py) vs the ROS controller on paired seeds (label ArduPilot-SITL).

  analysis/field_app_compare.py --ros data/batches/<ros>/batch.csv --app data/batches/<app>/batch.csv \
      --out results/field_app_sitl

Pairs runs on (gps_tag, seed). Per pair: touchdown error, state path (identical or not), time to land from the
core start, handoff timing (first transition into ALIGN after CORE), back-offs. Writes pairs.csv, summary.json,
README.md. Small n: descriptive, Wilcoxon only for information.
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.stats import wilcoxon


def num(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return None


def align_time(run_dir):
    """Seconds from CORE to the first ALIGN entry (event times in sim time for both versions)."""
    try:
        ev = json.loads((Path(run_dir) / "events.json").read_text())
    except Exception:                                       # noqa: BLE001
        return None
    tc = next((e["t"] for e in ev if e.get("event") == "phase" and e.get("phase") == "CORE"), None)
    ta = next((e["t"] for e in ev if e.get("event") == "transition" and e.get("to") == "ALIGN"), None)
    return None if tc is None or ta is None else round(ta - tc, 3)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ros", required=True)
    ap.add_argument("--app", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    ros = {(r["gps_tag"], int(r["seed"])): r for r in csv.DictReader(open(a.ros))}
    app = {(r["gps_tag"], int(r["seed"])): r for r in csv.DictReader(open(a.app))}
    keys = sorted(set(ros) & set(app))
    rows = []
    for k in keys:
        r, p = ros[k], app[k]
        rd = Path(a.ros).parent / "runs" / r["run_id"]
        pd = Path(a.app).parent / "runs" / p["run_id"]
        row = {"label": "ArduPilot-SITL", "gps_tag": k[0], "seed": k[1],
               "ros_status": r["status"], "app_status": p["status"],
               "ros_touchdown_err_m": num(r["touchdown_err_m"]), "app_touchdown_err_m": num(p["touchdown_err_m"]),
               "ros_success_10cm": r["success_10cm"], "app_success_10cm": p["success_10cm"],
               "ros_path": r["path"], "app_path": p["path"], "same_path": r["path"] == p["path"],
               "ros_time_to_land_s": num(r["time_to_land_from_core_s"]),
               "app_time_to_land_s": num(p["time_to_land_from_core_s"]),
               "ros_core_to_align_s": align_time(rd), "app_core_to_align_s": align_time(pd),
               "ros_n_backoff": r["n_backoff"], "app_n_backoff": p["n_backoff"],
               "ros_commit": r["git_commit"], "app_commit": p["git_commit"],
               "ros_dirty": r["git_dirty"], "app_dirty": p["git_dirty"]}
        if row["ros_touchdown_err_m"] is not None and row["app_touchdown_err_m"] is not None:
            row["td_err_app_minus_ros_m"] = round(row["app_touchdown_err_m"] - row["ros_touchdown_err_m"], 4)
        rows.append(row)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    if rows:
        with open(out / "pairs.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
            w.writeheader()
            w.writerows(rows)
    d = np.array([r["td_err_app_minus_ros_m"] for r in rows if r.get("td_err_app_minus_ros_m") is not None])

    def med(key):
        v = [r[key] for r in rows if r.get(key) is not None]
        return round(float(np.median(v)), 4) if v else None
    summ = {"label": "ArduPilot-SITL", "n_pairs": len(rows), "n_ros": len(ros), "n_app": len(app),
            "ros_completed": sum(r["ros_status"] == "completed" for r in rows),
            "app_completed": sum(r["app_status"] == "completed" for r in rows),
            "same_state_path": sum(r["same_path"] for r in rows),
            "ros_succ10": sum(r["ros_success_10cm"] == "True" for r in rows),
            "app_succ10": sum(r["app_success_10cm"] == "True" for r in rows),
            "ros_td_err_median_m": med("ros_touchdown_err_m"), "app_td_err_median_m": med("app_touchdown_err_m"),
            "td_err_diff_median_m": round(float(np.median(d)), 4) if len(d) else None,
            "td_err_diff_max_abs_m": round(float(np.abs(d).max()), 4) if len(d) else None,
            "wilcoxon_p": round(float(wilcoxon(d).pvalue), 4) if len(d) >= 5 and np.any(d != 0) else None,
            "ros_time_to_land_median_s": med("ros_time_to_land_s"), "app_time_to_land_median_s": med("app_time_to_land_s"),
            "ros_core_to_align_median_s": med("ros_core_to_align_s"), "app_core_to_align_median_s": med("app_core_to_align_s")}
    (out / "summary.json").write_text(json.dumps(summ, indent=1))
    print(json.dumps(summ, indent=1))


if __name__ == "__main__":
    main()
