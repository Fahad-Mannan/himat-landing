#!/usr/bin/env python3
"""Paired before/after comparison of two batches with the same seeds (label ArduPilot-SITL).

  analysis/compare_batches.py BEFORE.csv AFTER.csv --out results/<dir>/before_after.csv

Pairs runs by (variant, gps_tag, seed). For each metric: medians before/after, median paired difference
(after - before), seeds improved, Wilcoxon signed-rank p (information only, small n).
"""
from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path

import numpy as np
from scipy.stats import wilcoxon

METRICS = ["touchdown_err_m", "land_entry_err_m", "final_segment_drift_m", "time_to_land_from_core_s",
           "max_target_step_m_handoff", "max_target_rate_mps_handoff"]


def num(x):
    try:
        v = float(x)
        return v if math.isfinite(v) else None
    except (TypeError, ValueError):
        return None


def load(path):
    return {(r["variant"], r["gps_tag"] or r["gps_level"], int(r["seed"])): r for r in csv.DictReader(open(path))}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("before")
    ap.add_argument("after")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    B, A = load(a.before), load(a.after)
    groups = sorted({(k[0], k[1]) for k in B} & {(k[0], k[1]) for k in A})
    rows = []
    for v, g in groups:
        seeds = sorted({k[2] for k in B if k[:2] == (v, g)} & {k[2] for k in A if k[:2] == (v, g)})
        for m in METRICS:
            pairs = [(num(B[(v, g, s)][m]), num(A[(v, g, s)][m])) for s in seeds]
            pairs = [(b, x) for b, x in pairs if b is not None and x is not None]
            if len(pairs) < 3:
                continue
            d = np.array([x - b for b, x in pairs])
            p = float(wilcoxon(d).pvalue) if np.any(d != 0) else 1.0
            rows.append({"label": "ArduPilot-SITL", "variant": v, "gps": g, "metric": m, "n_pairs": len(pairs),
                         "median_before": round(float(np.median([b for b, _ in pairs])), 4),
                         "median_after": round(float(np.median([x for _, x in pairs])), 4),
                         "median_diff": round(float(np.median(d)), 4), "n_improved": int(np.sum(d < 0)),
                         "wilcoxon_p": round(p, 4)})
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    with open(a.out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    for r in rows:
        print(r)


if __name__ == "__main__":
    main()
