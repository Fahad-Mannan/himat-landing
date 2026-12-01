#!/usr/bin/env python3
"""Pre-registered SITL test (the project notes file, 2026-11-29 22:14): detector decimate 2 vs 1 (label ArduPilot-SITL).

  analysis/decimate_compare.py --data data/batches --out results/decimate_test
  # same metrics for the latency check (pre-registered 2026-11-29 23:41):
  analysis/decimate_compare.py --data data/batches --arms fa_lat_G1:lat,fa_lat0_G1:nolat --out results/latency_test

Field app, tracked descent, hard switch, field design, G1, seeds 401-410: fa_dec2_G1 vs fa_dec1_G1, paired on seed.
Per run: touchdown error; first-detection range (camera -> tag, from the app's obs.csv) for front ID 0 and down ID 1;
decision margin median and p5 per camera and tag; number of observations. Caveat: ideal sim images.
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.stats import wilcoxon

LABEL = "ArduPilot-SITL"
PAIRS = (("front", 0), ("down", 1), ("down", 0))


def run(d: Path):
    s = json.loads((d / "summary.json").read_text())
    obs = list(csv.DictReader(open(d / "field_app" / "obs.csv")))
    out = {"status": s["status"], "touchdown_err_m": s["metrics"].get("touchdown_err_m"),
           "path": "|".join(s["metrics"].get("state_path", []))}
    for cam in ("front", "down"):
        lat = [float(r["latency_s"]) for r in obs if r["camera"] == cam and r.get("latency_s") not in (None, "")]
        out[f"{cam}_latency_p50_ms"] = round(1000 * float(np.median(lat)), 1) if lat else None
        out[f"{cam}_latency_p95_ms"] = round(1000 * float(np.percentile(lat, 95)), 1) if lat else None
    for cam, tid in PAIRS:
        o = [r for r in obs if r["camera"] == cam and int(r["tag_id"]) == tid]
        k = f"{cam}_id{tid}"
        out[f"{k}_n"] = len(o)
        out[f"{k}_first_range_m"] = round(float(o[0]["range"]), 3) if o else None
        m = np.array([float(r["decision_margin"]) for r in o])
        out[f"{k}_margin_median"] = round(float(np.median(m)), 1) if len(m) else None
        out[f"{k}_margin_p5"] = round(float(np.percentile(m, 5)), 1) if len(m) else None
    ev = [json.loads(x) for x in open(d / "field_app" / "events.jsonl")]
    st = next((e for e in ev if e.get("event") == "camera" and "detector" in e), None)
    out["decimate"] = None if st is None else st["detector"]["settings"]["decimate"]
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default="data/batches")
    ap.add_argument("--out", required=True)
    ap.add_argument("--arms", default="fa_dec2_G1:dec2,fa_dec1_G1:dec1", help="batchA:nameA,batchB:nameB (A - B paired)")
    a = ap.parse_args()
    arms = [tuple(x.split(":")) for x in a.arms.split(",")]
    data, out = Path(a.data), Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    R, rows = {}, []
    for bname, arm in arms:
        b = data / bname
        for r in csv.DictReader(open(b / "batch.csv")):
            m = run(b / "runs" / r["run_id"])
            m.update({"label": LABEL, "arm": arm, "seed": int(r["seed"]), "git_commit": r["git_commit"],
                      "git_dirty": r["git_dirty"]})
            R[(arm, m["seed"])] = m
            rows.append(m)
    summ = {"label": LABEL, "arms": {}}
    for _, arm in arms:
        v = [x for x in rows if x["arm"] == arm]
        e = np.array([x["touchdown_err_m"] for x in v])
        a_ = {"n": len(v), "decimate_logged": sorted({x["decimate"] for x in v}, key=str),
              "completed": sum(x["status"] == "completed" for x in v),
              "succ10": int((e <= 0.10).sum()), "succ30": int((e <= 0.30).sum()),
              "td_err_median_m": round(float(np.median(e)), 4), "td_err_p90_m": round(float(np.percentile(e, 90)), 4),
              "paths_nominal": sum(x["path"].count("|") == 7 for x in v)}
        for cam in ("front", "down"):
            l50 = [x[f"{cam}_latency_p50_ms"] for x in v if x.get(f"{cam}_latency_p50_ms") is not None]
            a_[f"{cam}_latency_p50_ms_median_of_runs"] = round(float(np.median(l50)), 1) if l50 else None
        for cam, tid in PAIRS:
            k = f"{cam}_id{tid}"
            fr = [x[f"{k}_first_range_m"] for x in v if x[f"{k}_first_range_m"] is not None]
            a_[f"{k}_first_range_median_min_max_m"] = ([round(float(np.median(fr)), 3), round(float(min(fr)), 3),
                                                        round(float(max(fr)), 3)] if fr else None)
            mm = [x[f"{k}_margin_median"] for x in v if x[f"{k}_margin_median"] is not None]
            p5 = [x[f"{k}_margin_p5"] for x in v if x[f"{k}_margin_p5"] is not None]
            a_[f"{k}_margin_median_of_runs"] = round(float(np.median(mm)), 1) if mm else None
            a_[f"{k}_margin_p5_min_of_runs"] = round(float(min(p5)), 1) if p5 else None
            a_[f"{k}_n_obs_median"] = float(np.median([x[f"{k}_n"] for x in v]))
        summ["arms"][arm] = a_
    seeds = sorted({s for (_, s) in R})
    A_, B_ = arms[0][1], arms[1][1]
    d = np.array([R[(A_, s)]["touchdown_err_m"] - R[(B_, s)]["touchdown_err_m"] for s in seeds])
    fr = np.array([R[(A_, s)]["front_id0_first_range_m"] - R[(B_, s)]["front_id0_first_range_m"] for s in seeds])
    summ["paired"] = {"n": len(seeds), f"td_err_{A_}_minus_{B_}_median_m": round(float(np.median(d)), 4),
                      f"{A_}_better": int((d < 0).sum()),
                      "wilcoxon_p": round(float(wilcoxon(d).pvalue), 4) if np.any(d != 0) else None,
                      f"front_id0_first_range_{A_}_minus_{B_}_median_m": round(float(np.median(fr)), 3)}
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(out / "runs.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)
    (out / "summary.json").write_text(json.dumps(summ, indent=1))
    print(json.dumps(summ, indent=1))


if __name__ == "__main__":
    main()
