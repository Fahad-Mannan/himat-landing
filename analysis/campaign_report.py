#!/usr/bin/env python3
"""Campaign tables (label ArduPilot-SITL): success rates with Clopper-Pearson 95 % CIs, error statistics,
paired comparisons (same seed) against every other method, and sweep tables.

  analysis/campaign_report.py --batch data/batches/main_nominal_G1/batch.csv --out results/main_nominal_G1
  analysis/campaign_report.py --sweep cameras.front.tilt_deg --batch <csv> [--batch <csv> ...] \
      [--extra-batch data/batches/main_nominal_G1/batch.csv:hard_switch:37] --out results/tilt_sweep_G1

Success definitions (decision 2026-11-27): primary touchdown <= 0.10 m from the landing-tag centre,
secondary <= 0.30 m, plus touchdown detected. Every table states n. Paired tests: Wilcoxon signed-rank on
touchdown error, exact McNemar (binomial on discordant pairs) on success <= 0.10 m; small n, information only.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np
from scipy.stats import beta, binomtest, wilcoxon

LABEL = "ArduPilot-SITL"
ORDER = ["hard_switch", "perception_aware", "small_only", "large_only", "plnd_a", "plnd_a_high"]


def num(x):
    try:
        v = float(x)
        return v if math.isfinite(v) else None
    except (TypeError, ValueError):
        return None


def truthy(x):
    return str(x).strip().lower() in ("true", "1")


def cp(k, n, a=0.05):
    """Clopper-Pearson exact interval."""
    if n == 0:
        return (None, None)
    lo = 0.0 if k == 0 else float(beta.ppf(a / 2, k, n - k + 1))
    hi = 1.0 if k == n else float(beta.ppf(1 - a / 2, k + 1, n - k))
    return (lo, hi)


def load(paths):
    rows = []
    for p in paths:
        for r in csv.DictReader(open(p)):
            r["_batch_dir"] = str(Path(p).parent)
            rows.append(r)
    return rows


def stats(vals):
    v = [x for x in vals if x is not None]
    if not v:
        return {"n": 0}
    a = np.array(v)
    return {"n": len(v), "median": float(np.median(a)), "p90": float(np.percentile(a, 90)),
            "max": float(a.max()), "mean": float(a.mean())}


def summary_rows(rows, group_key):
    out = []
    groups = {}
    for r in rows:
        groups.setdefault(group_key(r), []).append(r)
    for g in sorted(groups, key=lambda k: (ORDER.index(k[0]) if k[0] in ORDER else 99, k[1:])):
        rs = groups[g]
        n = len(rs)
        res = {"label": LABEL, "group": "/".join(str(x) for x in g), "n": n}
        for name, key in (("touchdown", "touchdown_detected"), ("succ10", "success_10cm"), ("succ30", "success_30cm")):
            k = sum(truthy(r.get(key)) for r in rs)
            lo, hi = cp(k, n)
            res[f"{name}_k"] = k
            res[f"{name}_rate"] = round(k / n, 4) if n else None
            res[f"{name}_ci95"] = f"[{lo:.3f}, {hi:.3f}]" if n else ""
        td = stats([num(r.get("touchdown_err_m")) for r in rs])
        for k in ("median", "p90", "max"):
            res[f"td_err_{k}_m"] = round(td[k], 4) if td["n"] else None
        res["td_err_n"] = td["n"]
        for col, nm in (("err_at_h_land_m", "err_h_land_median_m"), ("time_to_land_from_core_s", "time_to_land_median_s"),
                        ("covis_observed_s", "covis_obs_median_s"), ("covis_pred_in_fov_s", "covis_pred_median_s"),
                        ("theta_eff_med_deg", "theta_eff_median_deg")):
            s = stats([num(r.get(col)) for r in rs])
            res[nm] = round(s["median"], 4) if s["n"] else None
        s = stats([num(r.get("theta_eff_p5_deg")) for r in rs])
        res["theta_eff_p5_min_deg"] = round(min(num(r.get("theta_eff_p5_deg")) for r in rs
                                                if num(r.get("theta_eff_p5_deg")) is not None), 2) if s["n"] else None
        s = [num(r.get("theta_eff_p95_deg")) for r in rs if num(r.get("theta_eff_p95_deg")) is not None]
        res["theta_eff_p95_max_deg"] = round(max(s), 2) if s else None
        res["runs_with_backoff"] = sum((num(r.get("n_backoff")) or 0) > 0 for r in rs)
        res["aborts"] = sum("ABORT" in (r.get("path") or "") for r in rs)
        pf = [num(r.get(f"det_{c}_processed_frac")) for r in rs for c in ("down", "front")]
        pf = [x for x in pf if x is not None]
        res["det_processed_frac_min"] = round(min(pf), 4) if pf else None
        res["git_commits"] = " ".join(sorted({r["git_commit"] for r in rs}))
        res["any_dirty"] = any(truthy(r.get("git_dirty")) for r in rs)
        out.append(res)
    return out


def paired(rows, key_fn):
    """All method pairs, matched on (gps_tag, seed)."""
    by = {}
    for r in rows:
        by.setdefault(r["variant"], {})[key_fn(r)] = r
    vs = [v for v in ORDER if v in by] + [v for v in by if v not in ORDER]
    out = []
    for i, a in enumerate(vs):
        for b in vs[i + 1:]:
            keys = sorted(set(by[a]) & set(by[b]))
            d = []
            for k in keys:
                x, y = num(by[a][k].get("touchdown_err_m")), num(by[b][k].get("touchdown_err_m"))
                if x is not None and y is not None:
                    d.append(x - y)
            d = np.array(d)
            p_w = float(wilcoxon(d).pvalue) if len(d) >= 3 and np.any(d != 0) else None
            sa = [truthy(by[a][k].get("success_10cm")) for k in keys]
            sb = [truthy(by[b][k].get("success_10cm")) for k in keys]
            n01 = sum((not x) and y for x, y in zip(sa, sb))
            n10 = sum(x and (not y) for x, y in zip(sa, sb))
            p_m = float(binomtest(n10, n10 + n01, 0.5).pvalue) if n10 + n01 > 0 else 1.0
            out.append({"label": LABEL, "a": a, "b": b, "n_pairs": len(keys), "n_err_pairs": len(d),
                        "td_err_median_diff_a_minus_b_m": round(float(np.median(d)), 4) if len(d) else None,
                        "a_better_seeds": int(np.sum(d < 0)), "b_better_seeds": int(np.sum(d > 0)),
                        "wilcoxon_p": None if p_w is None else round(p_w, 4),
                        "succ10_a_only": n10, "succ10_b_only": n01, "mcnemar_exact_p": round(p_m, 4)})
    return out


def write(path, rows):
    if not rows:
        return
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)


def md_table(rows, cols):
    lines = ["| " + " | ".join(cols) + " |", "|" + "---|" * len(cols)]
    for r in rows:
        lines.append("| " + " | ".join("" if r.get(c) is None else str(r.get(c)) for c in cols) + " |")
    return "\n".join(lines)


def sweep_value(r, key):
    for tok in (r.get("overrides") or "").split():
        if tok.startswith(key + "="):
            return float(tok.split("=", 1)[1])
    return None


def h_land_note(rows):
    """h_land of the runs (summary.json metrics.h_land_m, written from 2026-11-29; 0.4 m before)."""
    vals = set()
    for r in rows:
        try:
            s = json.loads((Path(r["_batch_dir"]) / "runs" / r["run_id"] / "summary.json").read_text())
            vals.add(s["metrics"].get("h_land_m", 0.4))
        except Exception:                                   # noqa: BLE001
            vals.add("unknown")
    return " / ".join(f"{v:g} m" if isinstance(v, float) else str(v) for v in sorted(vals, key=str))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--batch", action="append", required=True)
    ap.add_argument("--extra-batch", action="append", default=[],
                    help="csv:variant:sweep_value -> add that variant's runs with this sweep value")
    ap.add_argument("--sweep", default=None)
    ap.add_argument("--seeds", default=None, help="restrict to these seeds, e.g. 301-320")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    rows = load(a.batch)
    if a.sweep:
        for r in rows:
            r["_sweep"] = sweep_value(r, a.sweep)
        for spec in a.extra_batch:
            p, var, val = spec.rsplit(":", 2)
            for r in load([p]):
                if r["variant"] == var:
                    r["_sweep"] = float(val)
                    rows.append(r)
    if a.seeds:
        lo, hi = (int(x) for x in a.seeds.split("-"))
        rows = [r for r in rows if lo <= int(r["seed"]) <= hi]
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    if a.sweep:
        summ = summary_rows(rows, lambda r: (r["variant"], r["gps_tag"], r["_sweep"]))
        pr = []
    else:
        summ = summary_rows(rows, lambda r: (r["variant"], r["gps_tag"]))
        pr = paired(rows, lambda r: (r["gps_tag"], int(r["seed"])))
    write(out / "summary.csv", summ)
    write(out / "paired.csv", pr)
    cols = ["group", "n", "touchdown_rate", "succ10_rate", "succ10_ci95", "succ30_rate", "succ30_ci95",
            "td_err_median_m", "td_err_p90_m", "td_err_max_m", "err_h_land_median_m", "time_to_land_median_s",
            "covis_obs_median_s", "runs_with_backoff", "aborts", "det_processed_frac_min"]
    n_runs = len(rows)
    md = [f"Label: {LABEL}. Generated by analysis/campaign_report.py from {', '.join(a.batch + a.extra_batch)}.",
          f"n = {n_runs} runs in total; n per group is in the table.", "",
          "Notes (every result README):",
          "- Runs are not bit-reproducible: the same seed can differ between repeats (a few cm typically, up to ~6 cm "
          "observed 2026-11-29; timing-dependent scheduling of SITL, Gazebo and ROS); paired comparisons use one run per "
          "(method, seed).",
          "- Descent speeds differ: PLND-A / PLND-A-high descend in ArduPilot LAND at LAND_SPEED 0.5 m/s (below "
          "LAND_ALT_LOW 10 m) from 3 m / 6 m; HiMAT variants and small-/large-only descend at v_desc 0.3 m/s to "
          f"h_land {h_land_note(rows)}, then LAND.",
          "- Success: primary touchdown <= 0.10 m from the landing-tag centre, secondary <= 0.30 m; Clopper-Pearson 95 % CIs.",
          "",
          md_table(summ, cols), ""]
    if pr:
        md += ["Paired (same seed), a - b:", "",
               md_table(pr, ["a", "b", "n_pairs", "td_err_median_diff_a_minus_b_m", "a_better_seeds",
                             "b_better_seeds", "wilcoxon_p", "succ10_a_only", "succ10_b_only", "mcnemar_exact_p"])]
    (out / "tables.md").write_text("\n".join(md) + "\n")
    print("\n".join(md))


if __name__ == "__main__":
    main()
