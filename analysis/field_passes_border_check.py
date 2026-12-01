#!/usr/bin/env python3
"""Why the observed overlap exceeds the full-tag projection (label ArduPilot-SITL): ground-truth distance of the
nearest tag corner to the image border (coverage.csv pred_border_px, < 0 = a corner OUTSIDE the image) at the field
app's last front ID 0 detection and first down ID 1 detection of each run's first pass.

  python analysis/field_passes_border_check.py --passes results/field_passes_validation/sitl_runs/passes.csv \
      --search data/batches/fa_td_G1 data/batches/fa_td_G2 data/runs/shadow_passes \
      --out results/field_passes_validation/border_check.json
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--passes", required=True)
    ap.add_argument("--search", nargs="+", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    P = {x["run"]: x for x in csv.DictReader(open(a.passes)) if x["pass_index"] == "1"}
    rows = []
    for run, p in sorted(P.items()):
        d = next((q for s in a.search for q in (Path(s) / "runs" / run, Path(s) / run) if q.is_dir()), None)
        if d is None:
            continue
        app = d / ("field_app" if (d / "field_app").is_dir() else "field_app_shadow")
        ev = [json.loads(x) for x in open(app / "events.jsonl")]
        off = float(np.median([e["t_sim"] - e["t_app"] for e in ev if "t_sim" in e and "t_app" in e]))
        cov = list(csv.DictReader(open(d / "coverage.csv")))

        def near(cam, tid, t):
            c = [r for r in cov if r["camera"] == cam and r["tag_id"] == tid]
            ct = np.array([float(r["t"]) for r in c])
            return float(c[int(np.argmin(abs(ct - t)))]["pred_border_px"])
        rows.append({"run": run,
                     "front_border_px_at_last_det": near("front", "0", float(p["t_last_front_id0"]) + off),
                     "down_border_px_at_first_det": near("down", "1", float(p["t_first_down_id1"]) + off),
                     "heading_offset_deg": float(p["heading_offset_deg"]),
                     "obs_minus_proj_m": float(p["observed_overlap_m"]) - float(p["pred_overlap_projected_endpoint_attitude_m"])})
    A = np.array([[r[k] for k in ("front_border_px_at_last_det", "down_border_px_at_first_det", "heading_offset_deg",
                                  "obs_minus_proj_m")] for r in rows])
    st = lambda v: {"median": round(float(np.median(v)), 1), "min": round(float(v.min()), 1), "max": round(float(v.max()), 1)}
    out = {"label": "ArduPilot-SITL", "n": len(rows), "front_border_px_at_last_det": st(A[:, 0]),
           "down_border_px_at_first_det": st(A[:, 1]),
           "corr_front_border_vs_obs_minus_proj": round(float(np.corrcoef(A[:, 0], A[:, 3])[0, 1]), 2),
           "corr_abs_heading_vs_obs_minus_proj": round(float(np.corrcoef(abs(A[:, 2]), A[:, 3])[0, 1]), 2),
           "runs": rows}
    Path(a.out).write_text(json.dumps(out, indent=1))
    print(json.dumps({k: v for k, v in out.items() if k != "runs"}, indent=1))


if __name__ == "__main__":
    main()
