#!/usr/bin/env python3
"""Table 5 of the paper (simulation outcomes with Clopper-Pearson 95 % CIs), from the committed batch summaries and the
batch run lists (big misses). Label ArduPilot-SITL.

  python paper/figures/make_paper_tables.py [--batches ~/himat/data/batches]
"""
import argparse
import csv
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
OUT = Path(__file__).resolve().parent / "table_sim_main.tex"
NAMES = [("hard_switch", "HiMAT hard switch"), ("perception_aware", "HiMAT perception-aware"),
         ("small_only", "Small-only"), ("large_only", "Large-only"), ("plnd_a", "PLND-A (3 m)"),
         ("plnd_a_high", "PLND-A-high (6 m)")]
DESIGNS = [("Earlier, $h_\\mathrm{land}$ 0.4 m", {"G1": "main_certified_G1", "G2": "main_certified_G2"},
            {"G1": ["a_main_certified_G1"], "G2": ["A_main_certified_G2"]}),
           ("Field, blind LAND 0.8 m", {"G1": "field_design_G1", "G2": "field_design_G2"},
            {"G1": ["FD_main_G1_core", "FD_main_G1_rest"], "G2": ["FD_main_G2"]})]


def ci(s):
    lo, hi = [float(x) for x in s.strip("[]").split(",")]
    return f"[{lo:.3f}, {hi:.3f}]"


def big_misses(batches, dirs):
    c = {}
    for d in dirs:
        for r in csv.DictReader(open(Path(batches).expanduser() / d / "batch.csv")):
            try:
                e = float(r["touchdown_err_m"])
            except ValueError:
                e = float("inf")
            c[r["variant"]] = c.get(r["variant"], 0) + (e > 1.0)
    return c


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--batches", default="~/himat/data/batches")
    a = ap.parse_args()
    lines = ["\\begin{tabular}{llccccc}", "\\toprule",
             "Design & Method & GPS & $\\le$0.10 m [95\\% CI] & $\\le$0.30 m [95\\% CI] & $>$1 m & Median [m] \\\\",
             "\\midrule"]
    for dname, res, bat in DESIGNS:
        for key, name in NAMES:
            for lvl in ("G1", "G2"):
                rows = {r["group"].split("/")[0]: r for r in csv.DictReader(open(REPO / "results" / res[lvl] / "summary.csv"))}
                r = rows[key]
                bm = big_misses(a.batches, bat[lvl]).get(key, 0)
                lines.append(f"{dname} & {name} & {lvl} & {r['succ10_k']} {ci(r['succ10_ci95'])} & "
                             f"{r['succ30_k']} {ci(r['succ30_ci95'])} & {bm} & {float(r['td_err_median_m']):.3f} \\\\")
    lines += ["\\bottomrule", "\\end{tabular}"]
    OUT.write_text("\n".join(lines) + "\n")
    print(f"wrote {OUT} ({len(lines) - 6} rows)")


if __name__ == "__main__":
    main()
