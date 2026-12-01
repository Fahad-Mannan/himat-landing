#!/usr/bin/env python3
"""Post-hoc SITL equivalence check of fix-z-ground (pre-registered in the project notes file, 2026-11-30 afternoon).
Label ArduPilot-SITL. Arms (field app, tracked descent, hard switch, field design, G1, seeds 401-410):
  main      data/batches/fa_td_G1 (main field code, 2026-11-29)
  fix_0     fix-z-ground, injected z offset 0
  fix_10.2  fix-z-ground, injected z offset +10.2 m

  python analysis/z_offset_equivalence.py --main ~/himat-dev/data/batches/fa_td_G1/runs \
      --fix0 ~/himat-zfix/data/runs/zeq/off_0 --fix10 ~/himat-zfix/data/runs/zeq/off_10.2 \
      --out results/z_offset_equivalence
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.stats import binomtest, wilcoxon

from campaign_figures import cp


def load(d):
    out = {}
    for r in sorted(Path(d).expanduser().iterdir()):
        if not (r / "summary.json").exists() or not (r / "field_app" / "events.jsonl").exists():
            continue
        s = json.loads((r / "summary.json").read_text())
        ev = [json.loads(x) for x in open(r / "field_app" / "events.jsonl")]
        td = next((e for e in ev if e.get("event") == "tracked_descent_end"), None)
        core = next((e for e in ev if e.get("event") == "phase" and e.get("phase") == "CORE"), {})
        m = s.get("metrics", {})
        out[int(s["seed"])] = {"run": r.name, "commit": s.get("git_commit", "")[:7], "dirty": s.get("git_dirty"),
                               "path": "|".join(e["to"] for e in ev if e.get("event") == "transition"),
                               "td_exit": td.get("reason") if td else None,
                               "land_h": None if not td else round(float(td.get("h_est")), 3),
                               "core_h_rel": core.get("h_rel"), "z_ground": core.get("z_ground"),
                               "err": m.get("touchdown_err_m"), "touchdown": m.get("touchdown_detected")}
    return out


def mcnemar(a, b):
    """exact McNemar on discordant pairs (a only, b only)"""
    n = a + b
    return 1.0 if n == 0 else round(binomtest(a, n, 0.5).pvalue, 4)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--main", required=True)
    ap.add_argument("--fix0", required=True)
    ap.add_argument("--fix10", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    arms = {"main": load(a.main), "fix_0": load(a.fix0), "fix_10.2": load(a.fix10)}
    seeds = sorted(set.intersection(*[set(v) for v in arms.values()]))
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    rows = []
    for sd in seeds:
        r = {"label": "ArduPilot-SITL (post-hoc)", "seed": sd}
        for k, v in arms.items():
            x = v[sd]
            r.update({f"{k}_err_m": None if x["err"] is None else round(float(x["err"]), 4), f"{k}_path": x["path"],
                      f"{k}_td_exit": x["td_exit"], f"{k}_land_h": x["land_h"], f"{k}_core_h_rel": x["core_h_rel"],
                      f"{k}_z_ground": x["z_ground"], f"{k}_commit": x["commit"], f"{k}_dirty": x["dirty"]})
        rows.append(r)
    with open(out / "pairs.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    summ = {"label": "ArduPilot-SITL, post-hoc", "n_seeds": len(seeds), "seeds": seeds, "arms": {}, "comparisons": {}}
    for k in arms:
        e = np.array([r[f"{k}_err_m"] for r in rows], float)
        k10, k30 = int((e <= 0.10).sum()), int((e <= 0.30).sum())
        summ["arms"][k] = {"n": len(e), "within_0.10": k10, "ci_0.10": cp(k10, len(e)), "within_0.30": k30,
                           "ci_0.30": cp(k30, len(e)), "median_m": round(float(np.median(e)), 4),
                           "p90_m": round(float(np.percentile(e, 90)), 4),
                           "td_exit": {x: sum(r[f"{k}_td_exit"] == x for r in rows) for x in {r[f"{k}_td_exit"] for r in rows}},
                           "land_h_range": [min(r[f"{k}_land_h"] for r in rows), max(r[f"{k}_land_h"] for r in rows)],
                           "commits": sorted({f"{r[f'{k}_commit']}{' dirty' if r[f'{k}_dirty'] else ''}" for r in rows})}
    for x, y in (("fix_0", "main"), ("fix_10.2", "fix_0"), ("fix_10.2", "main")):
        ex = np.array([r[f"{x}_err_m"] for r in rows], float)
        ey = np.array([r[f"{y}_err_m"] for r in rows], float)
        same = sum(r[f"{x}_path"] == r[f"{y}_path"] for r in rows)
        c = {"paths_identical": f"{same}/{len(rows)}",
             "median_diff_m": round(float(np.median(ex - ey)), 4),
             "wilcoxon_p": round(float(wilcoxon(ex, ey).pvalue), 4) if np.any(ex != ey) else 1.0}
        for thr in (0.10, 0.30):
            a_only = int(((ex <= thr) & (ey > thr)).sum())
            b_only = int(((ex > thr) & (ey <= thr)).sum())
            c[f"mcnemar_{thr:.2f}"] = {f"{x}_only": a_only, f"{y}_only": b_only, "p": mcnemar(a_only, b_only)}
        summ["comparisons"][f"{x} vs {y}"] = c
    (out / "summary.json").write_text(json.dumps(summ, indent=1))
    print(json.dumps(summ, indent=1))


if __name__ == "__main__":
    main()
