#!/usr/bin/env python3
"""Make a field-style data sheet for SITL field-app runs from Gazebo ground truth (TEST of the field pipeline only;
label ArduPilot-SITL). touchdown_fwd_cm / touchdown_right_cm = base_link at the last ground-truth sample relative to
the landing-tag centre, + = beyond the tag along the approach / right of travel (the convention the tape uses).
Cross-check: hypot equals the batch's touchdown_err_m.

  python analysis/sitl_datasheet.py --batch data/batches/fa_td_G1 --out <sheet.csv>
"""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np
import yaml


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--batch", nargs="+", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    rows = []
    for b in a.batch:
        bc = {r["run_id"]: r for r in csv.DictReader(open(Path(b) / "batch.csv"))} if (Path(b) / "batch.csv").exists() else {}
        for run in sorted(p for p in (Path(b) / "runs").iterdir() if (p / "gt.csv").exists()):
            meta = json.loads((run / "field_app" / "meta.json").read_text())
            w = Path(meta["args"]["world_dir"])
            man = yaml.safe_load(open(w / "manifest.yaml"))
            lay = yaml.safe_load(open(w / "layout.yaml"))
            L = np.array(next(t["pose"][:3] for t in man["derived"]["tags"] if t["id"] == 1), float)
            last = list(csv.DictReader(open(run / "gt.csv")))[-1]
            p = np.array([float(last["x"]), float(last["y"])])
            a_ = float(lay["approach_yaw_enu_rad"])
            u, left = np.array([math.cos(a_), math.sin(a_)]), np.array([-math.sin(a_), math.cos(a_)])
            d = p - L[:2]
            fwd, right = 100 * float(d @ u), -100 * float(d @ left)
            ref = bc.get(run.name, {}).get("touchdown_err_m")
            rows.append({"run": run.name, "_dir": str(run), "touchdown": "yes",
                         "touchdown_fwd_cm": round(fwd, 1), "touchdown_right_cm": round(right, 1),
                         "batch_touchdown_err_cm": None if ref in (None, "") else round(100 * float(ref), 1),
                         "label": "ArduPilot-SITL"})
    with open(a.out, "w", newline="") as fh:
        wr = csv.DictWriter(fh, fieldnames=list(rows[0]))
        wr.writeheader()
        wr.writerows(rows)
    for r in rows:
        print(r["_dir"][-45:], r["touchdown_fwd_cm"], r["touchdown_right_cm"],
              round(math.hypot(r["touchdown_fwd_cm"], r["touchdown_right_cm"]), 1), r["batch_touchdown_err_cm"])


if __name__ == "__main__":
    main()
