#!/usr/bin/env python3
"""Tracked descent vs the 0.8 m blind LAND, paired on seed (label ArduPilot-SITL).

  analysis/td_vs_blind.py --data data/batches --out results/tracked_descent_main

Blind: FD_main_G2 / FD_main_G1_core (variants hard_switch, perception_aware, small_only; commit 0f95adf).
Tracked: TD_main_G2 / TD_main_G1 (variants *_tracked; commit 41904fc: tracked descent + touchdown guard). Same seeds
301-330, field design, spawn settings, h_land 0.8 m. Per method and GPS level: success <= 0.10 / 0.30 m (exact McNemar
on discordant pairs), touchdown error median / p90 (Wilcoxon), LAND-request height and the blind segment from the
LAND request to touchdown (ground truth), and the tracked-descent exit reasons (td_height / td_blind_timeout /
td_touchdown_guard) from the run events.
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.stats import beta, binomtest, wilcoxon

LABEL = "ArduPilot-SITL"
METHODS = ("hard_switch", "perception_aware", "small_only")
SETS = {"G2": ("FD_main_G2", "TD_main_G2"), "G1": ("FD_main_G1_core", "TD_main_G1")}


def cp(k, n):
    lo = 0.0 if k == 0 else float(beta.ppf(0.025, k, n - k + 1))
    hi = 1.0 if k == n else float(beta.ppf(0.975, k + 1, n - k))
    return [round(lo, 3), round(hi, 3)]


def f(r, k):
    try:
        return float(r[k])
    except (TypeError, ValueError, KeyError):
        return float("nan")


def td_reason(run_dir: Path):
    try:
        ev = json.loads((run_dir / "events.json").read_text())
    except Exception:                                           # noqa: BLE001
        return None
    e = next((x for x in ev if x.get("event") == "tracked_descent_end"), None)
    return e.get("reason") if e else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default="data/batches")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    data, out = Path(a.data), Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    summ, rows = {"label": LABEL, "levels": {}}, []
    for g, (bb, tb) in SETS.items():
        if not (data / tb / "batch.csv").exists():
            continue
        B = {(r["variant"], int(r["seed"])): r for r in csv.DictReader(open(data / bb / "batch.csv"))}
        T = {(r["variant"], int(r["seed"])): r for r in csv.DictReader(open(data / tb / "batch.csv"))}
        lv = {}
        for m in METHODS:
            seeds = sorted(s for (v, s) in T if v == m + "_tracked" and (m, s) in B)
            if not seeds:
                continue
            tb_, bl = [T[(m + "_tracked", s)] for s in seeds], [B[(m, s)] for s in seeds]
            et, eb = np.array([f(r, "touchdown_err_m") for r in tb_]), np.array([f(r, "touchdown_err_m") for r in bl])
            reasons = [td_reason(data / tb / "runs" / r["run_id"]) for r in tb_]
            res = {"n_pairs": len(seeds), "commits": sorted({r["git_commit"] for r in tb_} | {r["git_commit"] for r in bl}),
                   "dirty": sorted({r["git_dirty"] for r in tb_} | {r["git_dirty"] for r in bl})}
            for thr, name in ((0.10, "succ10"), (0.30, "succ30")):
                st, sb = et <= thr, eb <= thr
                a_only, b_only = int(np.sum(st & ~sb)), int(np.sum(sb & ~st))
                res[name] = {"tracked": [int(st.sum()), cp(int(st.sum()), len(seeds))],
                             "blind": [int(sb.sum()), cp(int(sb.sum()), len(seeds))],
                             "tracked_only": a_only, "blind_only": b_only,
                             "mcnemar_p": round(float(binomtest(a_only, a_only + b_only, 0.5).pvalue), 4) if a_only + b_only else 1.0}
            d = et - eb
            res["td_err_median_p90_m"] = {"tracked": [round(float(np.median(et)), 4), round(float(np.percentile(et, 90)), 4)],
                                          "blind": [round(float(np.median(eb)), 4), round(float(np.percentile(eb, 90)), 4)]}
            res["paired_median_diff_m"] = round(float(np.median(d)), 4)
            res["tracked_better_seeds"] = int((d < 0).sum())
            res["wilcoxon_p"] = round(float(wilcoxon(d).pvalue), 6) if np.any(d != 0) else None
            for k in ("final_segment_drift_m", "land_entry_height_m", "land_entry_err_m"):
                vt = [f(r, k) for r in tb_ if not np.isnan(f(r, k))]
                vb = [f(r, k) for r in bl if not np.isnan(f(r, k))]
                res[k + "_median"] = {"tracked": round(float(np.median(vt)), 4) if vt else None,
                                      "blind": round(float(np.median(vb)), 4) if vb else None}
            res["td_end_reasons"] = {x: reasons.count(x) for x in ("td_height", "td_blind_timeout", "td_touchdown_guard", None)}
            res["paths_tracked_with_td"] = sum("TRACKED_DESCENT" in r["path"] for r in tb_)
            res["backoff_runs"] = {"tracked": sum(int(r["n_backoff"] or 0) > 0 for r in tb_),
                                   "blind": sum(int(r["n_backoff"] or 0) > 0 for r in bl)}
            lv[m] = res
            for s, rt, rb, rs in zip(seeds, tb_, bl, reasons):
                rows.append({"label": LABEL, "gps": g, "method": m, "seed": s, "td_err_tracked_m": f(rt, "touchdown_err_m"),
                             "td_err_blind_m": f(rb, "touchdown_err_m"), "final_drift_tracked_m": f(rt, "final_segment_drift_m"),
                             "final_drift_blind_m": f(rb, "final_segment_drift_m"),
                             "land_height_tracked_m": f(rt, "land_entry_height_m"), "land_height_blind_m": f(rb, "land_entry_height_m"),
                             "td_end_reason": rs, "path_tracked": rt["path"], "path_blind": rb["path"]})
        summ["levels"][g] = lv
    with open(out / "pairs.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    (out / "summary.json").write_text(json.dumps(summ, indent=1))
    print(json.dumps(summ, indent=1))


if __name__ == "__main__":
    main()
