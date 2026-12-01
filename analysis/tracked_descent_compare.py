#!/usr/bin/env python3
"""Pre-registered tracked-descent test (the project notes file, amendment 2026-11-29 20:31; label ArduPilot-SITL).

  analysis/tracked_descent_compare.py --data data/batches --out results/tracked_descent_test

Field app, field design, hard switch, seeds 401-410, G1 and G2: tracked descent (fa_td_<G>) vs the 0.8 m blind LAND
(fa_blind_<G>), paired on seed. Per run (ground truth from gt.csv / summary.json):
  touchdown_err_m, success <= 0.10 / 0.30 m
  land_req_height_m        base_link height above ground when LAND was requested (blind: ~0.8, tracked: ~0.30)
  drift_land_req_to_td_m   horizontal motion from the LAND request to touchdown (the truly blind segment)
  drift_0p8_to_td_m        horizontal motion from the first crossing of 0.8 m to touchdown (same segment for both)
  vz_touchdown_mps         mean descent speed over the 0.25 s before touchdown
  bounce_m                 max rise of base_link above its touchdown height within 3 s after touchdown
  t_req_to_td_s            LAND request -> touchdown
  td_end_reason            tracked descent: td_height | td_blind_timeout
Decision rule (pre-registered): recommend tracked descent only if within-0.30 m success is not worse in G1 and G2,
the median error improves, and there are no new safety problems.
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.stats import beta, binomtest, wilcoxon

LABEL = "ArduPilot-SITL"


def cp(k, n):
    lo = 0.0 if k == 0 else float(beta.ppf(0.025, k, n - k + 1))
    hi = 1.0 if k == n else float(beta.ppf(0.975, k + 1, n - k))
    return round(lo, 3), round(hi, 3)


def run_metrics(d: Path):
    s = json.loads((d / "summary.json").read_text())
    m = s["metrics"]
    gt = np.array([[float(r[k]) for k in ("t", "x", "y", "z")] for r in csv.DictReader(open(d / "gt.csv"))])
    ev = [json.loads(x) for x in open(d / "field_app" / "events.jsonl")]
    t_req = m.get("land_entry_t")
    t_td = m.get("touchdown_t")
    out = {"status": s["status"], "touchdown_err_m": m.get("touchdown_err_m"), "path": "|".join(m.get("state_path", [])),
           "touchdown_detected": t_td is not None, "land_requested": t_req is not None}
    end = next((e for e in ev if e.get("event") == "tracked_descent_end"), None)
    out["td_end_reason"] = end.get("reason") if end else None
    out["td_end_h_est"] = end.get("h_est") if end else None
    out["td_end_landing_age_s"] = end.get("landing_age") if end else None
    if t_td is None:
        return out
    i_td = int(np.searchsorted(gt[:, 0], t_td))
    p_td = gt[min(i_td, len(gt) - 1)]
    rest_z = p_td[3]
    if t_req is not None:
        i_r = int(np.searchsorted(gt[:, 0], t_req))
        out["land_req_height_m"] = round(float(gt[i_r, 3]), 3)
        out["drift_land_req_to_td_m"] = round(float(np.hypot(*(p_td[1:3] - gt[i_r, 1:3]))), 4)
        out["t_req_to_td_s"] = round(float(t_td - t_req), 2)
    i8 = next((i for i in range(i_td, 0, -1) if gt[i, 3] >= 0.8), None)
    if i8 is not None:
        out["drift_0p8_to_td_m"] = round(float(np.hypot(*(p_td[1:3] - gt[i8, 1:3]))), 4)
    w = (gt[:, 0] >= t_td - 0.25) & (gt[:, 0] <= t_td)
    if w.sum() >= 2:
        g = gt[w]
        out["vz_touchdown_mps"] = round(float(-(g[-1, 3] - g[0, 3]) / (g[-1, 0] - g[0, 0])), 3)
    a = (gt[:, 0] > t_td) & (gt[:, 0] <= t_td + 3.0)
    out["bounce_m"] = round(float(max(0.0, gt[a, 3].max() - rest_z)) if a.any() else 0.0, 4)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default="data/batches")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    data, out = Path(a.data), Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    rows, summ = [], {"label": LABEL, "by_level": {}}
    for g in ("G1", "G2"):
        runs = {}
        for arm in ("td", "blind"):
            b = data / f"fa_{arm}_{g}"
            for r in csv.DictReader(open(b / "batch.csv")):
                mm = run_metrics(b / "runs" / r["run_id"])
                mm.update({"label": LABEL, "gps": g, "arm": "tracked" if arm == "td" else "blind_0p8", "seed": int(r["seed"]),
                           "run_id": r["run_id"], "git_commit": r["git_commit"], "git_dirty": r["git_dirty"]})
                runs[(arm, int(r["seed"]))] = mm
                rows.append(mm)
        seeds = sorted({s for (_, s) in runs})
        lvl = {}
        for arm in ("td", "blind"):
            R = [runs[(arm, s)] for s in seeds if (arm, s) in runs]
            e = np.array([x["touchdown_err_m"] for x in R if x["touchdown_err_m"] is not None])
            k10, k30 = int((e <= 0.10).sum()), int((e <= 0.30).sum())
            f = lambda k: [x[k] for x in R if x.get(k) is not None]
            lvl[arm] = {"n": len(R), "completed": sum(x["status"] == "completed" for x in R),
                        "touchdown_detected": sum(x["touchdown_detected"] for x in R),
                        "land_requested": sum(x["land_requested"] for x in R),
                        "succ10": [k10, cp(k10, len(R))], "succ30": [k30, cp(k30, len(R))],
                        "td_err_median_m": round(float(np.median(e)), 4), "td_err_p90_m": round(float(np.percentile(e, 90)), 4),
                        "td_err_max_m": round(float(e.max()), 4),
                        "drift_land_req_to_td_median_m": round(float(np.median(f("drift_land_req_to_td_m"))), 4),
                        "drift_0p8_to_td_median_p90_m": [round(float(np.median(f("drift_0p8_to_td_m"))), 4),
                                                         round(float(np.percentile(f("drift_0p8_to_td_m"), 90)), 4)],
                        "land_req_height_median_m": round(float(np.median(f("land_req_height_m"))), 3),
                        "vz_touchdown_median_max_mps": [round(float(np.median(f("vz_touchdown_mps"))), 3),
                                                        round(float(np.max(f("vz_touchdown_mps"))), 3)],
                        "bounce_max_m": round(float(np.max(f("bounce_m"))), 4),
                        "t_req_to_td_median_max_s": [round(float(np.median(f("t_req_to_td_s"))), 2),
                                                     round(float(np.max(f("t_req_to_td_s"))), 2)],
                        "paths": sorted({x["path"] for x in R}),
                        "td_end_reasons": {r: sum(x["td_end_reason"] == r for x in R) for r in ("td_height", "td_blind_timeout")}
                        if arm == "td" else None}
        pairs = [s for s in seeds if ("td", s) in runs and ("blind", s) in runs]
        d = np.array([runs[("td", s)]["touchdown_err_m"] - runs[("blind", s)]["touchdown_err_m"] for s in pairs])
        s30t = [runs[("td", s)]["touchdown_err_m"] <= 0.30 for s in pairs]
        s30b = [runs[("blind", s)]["touchdown_err_m"] <= 0.30 for s in pairs]
        a_only, b_only = sum(x and not y for x, y in zip(s30t, s30b)), sum(y and not x for x, y in zip(s30t, s30b))
        lvl["paired"] = {"n_pairs": len(pairs), "td_minus_blind_median_m": round(float(np.median(d)), 4),
                         "tracked_better_seeds": int((d < 0).sum()),
                         "wilcoxon_p": round(float(wilcoxon(d).pvalue), 4) if np.any(d != 0) else None,
                         "succ30_tracked_only": a_only, "succ30_blind_only": b_only,
                         "succ30_mcnemar_p": round(float(binomtest(a_only, a_only + b_only, 0.5).pvalue), 4) if a_only + b_only else 1.0}
        summ["by_level"][g] = lvl
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(out / "runs.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)
    # pre-registered decision rule (criterion 3, safety, also needs the per-run review in the README)
    crit = {}
    for g, lvl in summ["by_level"].items():
        crit[g] = {"succ30_not_worse": lvl["td"]["succ30"][0] >= lvl["blind"]["succ30"][0],
                   "median_improves": lvl["td"]["td_err_median_m"] < lvl["blind"]["td_err_median_m"],
                   "all_touchdowns_and_lands": lvl["td"]["touchdown_detected"] == lvl["td"]["n"]
                   and lvl["td"]["land_requested"] == lvl["td"]["n"]}
    summ["decision_criteria"] = crit
    (out / "summary.json").write_text(json.dumps(summ, indent=1))
    print(json.dumps(summ, indent=1))


if __name__ == "__main__":
    main()
