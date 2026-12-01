#!/usr/bin/env python3
"""Front-camera guidance-tag (ID 0) detections in fixed 5 s bins, every run (label `field`): count, rate, estimated
fraction of the 15 Hz detector cap (frames without a tag are not logged, so this is an estimate), median range,
tag-derived height and vehicle displacement within the bin (from p_local - p_rel). Complements field_passes.hover_windows,
which needs >= 5 s of near-stillness.

  python analysis/field_front_rate_bins.py --runs data/field/2026-11-30 --out results/field_2026-11-30/front_rate_bins.csv
"""
import argparse
import csv
import os
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import field_passes as FP  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--bin-s", type=float, default=5.0)
    a = ap.parse_args()
    rows = []
    for d in sorted({Path(dp) for dp, _, fs in os.walk(Path(a.runs).expanduser(), followlinks=True) if "meta.json" in fs}):
        f = [o for o in FP.load_obs(d) if o["camera"] == "front" and o["id"] == 0]
        if not f:
            continue
        t = np.array([o["t"] for o in f])
        for t0 in np.arange(t.min(), t.max(), a.bin_s):
            sel = [o for o in f if t0 <= o["t"] < t0 + a.bin_s]
            if not sel:
                continue
            veh = np.array([(o["p_local"] - o["p_rel"])[:2] for o in sel])
            rows.append({"label": "field", "run": d.name, "t0": round(t0, 2), "n_det": len(sel),
                         "rate_hz": round(len(sel) / a.bin_s, 2),
                         "frac_of_cap_est": round(min(len(sel) / a.bin_s / FP.DET_CAP_HZ, 1.0), 3),
                         "range_median_m": round(float(np.median([o["range"] for o in sel])), 2),
                         "h_tag_median_m": round(float(np.median([-o["p_rel"][2] for o in sel])), 2),
                         "margin_median": round(float(np.median([o["margin"] for o in sel])), 1),
                         "vehicle_disp_m": round(float(np.linalg.norm(veh[-1] - veh[0])), 2)})
    with open(a.out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(f"wrote {a.out} ({len(rows)} bins)")


if __name__ == "__main__":
    main()
