#!/usr/bin/env python3
"""Paired comparison of HiMAT variants from a run_batch.py batch (label ArduPilot-SITL).

  analysis/compare_paired.py data/batches/<name>/batch.csv --baseline hard_switch --out results/<dir>

Per gps level and variant: n, success rate, median / p90 of the error metrics, time to land and
handoff smoothness. Paired (same seed) differences variant - baseline: median difference, number of
seeds where the variant is better, and the Wilcoxon signed-rank p-value (two-sided; reported for
information only -- small n).
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np
from scipy.stats import wilcoxon

METRICS = [("touchdown_err_m", "lower"), ("err_at_h_land_m", "lower"), ("drift_h_land_to_touchdown_m", "lower"), ("land_entry_err_m", "lower"), ("final_segment_drift_m", "lower"),
           ("time_to_land_from_core_s", "lower"), ("max_target_step_m_handoff", "lower"),
           ("max_target_rate_mps_handoff", "lower"), ("setpoint_jump_m", "lower"),
           ("first_landing_obs_dist_m", None), ("handoff_innovation_m", None), ("n_lost_landing", "lower"),
           ("ekf_drift_since_core_m_max", None), ("gps_err_injected_rms_m", None)]


def num(x):
    try:
        v = float(x)
        return v if math.isfinite(v) else None
    except (TypeError, ValueError):
        return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("batch_csv")
    ap.add_argument("--baseline", default="hard_switch")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    rows = list(csv.DictReader(open(args.batch_csv)))
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    levels = sorted({r["gps_tag"] or r["gps_level"] for r in rows})
    variants = sorted({r["variant"] for r in rows})
    summary, paired = [], []
    for lv in levels:
        for v in variants:
            R = [r for r in rows if (r["gps_tag"] or r["gps_level"]) == lv and r["variant"] == v]
            if not R:
                continue
            row = {"label": "ArduPilot-SITL", "gps": lv, "variant": v, "n": len(R),
                   "success_rate": sum(r["success"] == "True" for r in R) / len(R),
                   "n_completed": sum(r["status"] == "completed" for r in R),
                   "dirty_runs": sum(r["git_dirty"] == "True" for r in R),
                   "git_commits": "|".join(sorted({r["git_commit"] for r in R}))}
            for k, _ in METRICS:
                x = [num(r[k]) for r in R if num(r[k]) is not None]
                row[f"{k}_median"] = round(float(np.median(x)), 4) if x else None
                row[f"{k}_p90"] = round(float(np.percentile(x, 90)), 4) if x else None
                row[f"{k}_max"] = round(float(np.max(x)), 4) if x else None
            row["handoff_camera"] = "|".join(sorted({r["handoff_camera"] for r in R if r["handoff_camera"]}))
            row["median_wall_s"] = round(float(np.median([num(r["wall_s"]) for r in R])), 1)
            summary.append(row)
        base = {int(r["seed"]): r for r in rows if (r["gps_tag"] or r["gps_level"]) == lv and r["variant"] == args.baseline}
        for v in variants:
            if v == args.baseline:
                continue
            V = {int(r["seed"]): r for r in rows if (r["gps_tag"] or r["gps_level"]) == lv and r["variant"] == v}
            seeds = sorted(set(base) & set(V))
            for k, better in METRICS:
                if better is None:
                    continue
                d = [(num(V[s][k]), num(base[s][k])) for s in seeds]
                d = [(a, b) for a, b in d if a is not None and b is not None]
                if len(d) < 3:
                    continue
                diff = np.array([a - b for a, b in d])
                try:
                    p = float(wilcoxon(diff).pvalue) if np.any(diff != 0) else 1.0
                except ValueError:
                    p = None
                paired.append({"label": "ArduPilot-SITL", "gps": lv, "variant": v, "baseline": args.baseline,
                               "metric": k, "n_pairs": len(d), "median_diff": round(float(np.median(diff)), 4),
                               "variant_better_count": int(np.sum(diff < 0)), "tie_count": int(np.sum(diff == 0)),
                               "wilcoxon_p": None if p is None else round(p, 4)})
    for name, data in (("summary.csv", summary), ("paired.csv", paired)):
        with open(out / name, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(data[0].keys()))
            w.writeheader()
            w.writerows(data)
    (out / "source.json").write_text(json.dumps({"batch_csv": args.batch_csv, "script": "analysis/compare_paired.py",
                                                 "baseline": args.baseline}, indent=1))
    for s in summary:
        print({k: s[k] for k in ("gps", "variant", "n", "success_rate", "touchdown_err_m_median", "touchdown_err_m_p90",
                                 "land_entry_err_m_median", "final_segment_drift_m_median",
                                 "time_to_land_from_core_s_median", "max_target_step_m_handoff_median",
                                 "max_target_step_m_handoff_max", "first_landing_obs_dist_m_median",
                                 "n_lost_landing_median", "ekf_drift_since_core_m_max_median", "median_wall_s")})
    for p in paired:
        print(p)


if __name__ == "__main__":
    main()
