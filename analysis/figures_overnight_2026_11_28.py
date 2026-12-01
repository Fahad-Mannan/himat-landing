#!/usr/bin/env python3
"""Paper figures for the overnight 2026-11-28 campaign, batches A-D (label ArduPilot-SITL); PNG + PDF + CSV each.
Same style as analysis/campaign_figures.py (whose helpers it reuses).

  analysis/figures_overnight_2026_11_28.py --data data/batches --out results/figures_overnight_2026-11-28 \
      [--c-ref C_ref_gps_G1]

Reads only batch.csv / tags.csv of runs in data/batches (git-ignored); every plotted number is in the figure's CSV.
  fig_A_G2_success    A: success <= 0.10 / 0.30 m per method, Clopper-Pearson 95 % CI (n = 30 each, G2)
  fig_A_G2_error      A: touchdown error per run per method (log scale), bar = median
  fig_A_G2_outcomes   A: HiMAT vs PLND-A-high vs small-only: success <= 0.30 m and big miss > 1.0 m, 95 % CI
  fig_B_rate          B: touchdown error and detection gap vs detector rate, certified vs naive (n = 20 per cell)
  fig_C_gpsfree       C: touchdown error GPS-free vs GPS, paired per seed (n = 20 per variant); the GPS reference
                      batch is --c-ref (default C_ref_gps_G1, same commit as of 2026-11-29)
  fig_D_stress        D: touchdown error per run per stress cell vs reference (n = 10 per cell)
  --only FD           Sunday-night batch 2026-11-29 (field design): fig_FD_G2_* and fig_FD_G1_* (success, error,
                      outcomes), written to --out (use results/figures_field_design)
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from campaign_figures import (C1, C2, INK, INK2, NAMES, ORDER, cp, detection_gap, f, plt, rows,  # noqa: E402
                              run_dir, save)

REPO = Path(__file__).resolve().parents[1]
LBL_G2, LBL_G1 = "ArduPilot-SITL, G2", "ArduPilot-SITL, G1"


def _rate_points(ax, x, tab, col, lab, key="rate"):
    r = np.array([t[key] for t in tab])
    err = np.array([[t[key] - t["ci95_lo"], t["ci95_hi"] - t[key]] for t in tab]).T
    ax.errorbar(x, r, yerr=err, fmt="o", ms=5, color=col, ecolor=col, elinewidth=1.4, capsize=0, label=lab)


def fig_A(data, out):
    fig_main_set(data, out, ["A_main_certified_G2"], LBL_G2, "fig_A_G2", "Degraded GPS")


def fig_main_set(data, out, batches, lbl, prefix, title_word):
    """Success / error / outcome figures for a set of batches of the same GPS level (methods present only)."""
    A = [r for b in batches for r in rows(data / b / "batch.csv")]
    order = [v for v in ORDER if any(r["variant"] == v for r in A)]
    n_per = {v: sum(r["variant"] == v for r in A) for v in order}
    ntxt = f"n = {min(n_per.values())} per method" if len(set(n_per.values())) == 1 else "n per method in CSV"
    LBL_G2 = lbl                                            # noqa: N806 (keeps the original body)
    ORDER_ = order
    tab = []
    for v in ORDER_:
        rs = [r for r in A if r["variant"] == v]
        n = len(rs)
        for thr, key in ((0.10, "success_10cm"), (0.30, "success_30cm")):
            k = sum(r[key] == "True" for r in rs)
            lo, hi = cp(k, n)
            tab.append({"label": LBL_G2, "method": v, "threshold_m": thr, "n": n, "k": k, "rate": k / n,
                        "ci95_lo": lo, "ci95_hi": hi})
    fig, ax = plt.subplots(figsize=(7.2, 3.0))
    x = np.arange(len(ORDER_))
    for j, (thr, col, lab) in enumerate(((0.10, C1, "≤ 0.10 m"), (0.30, C2, "≤ 0.30 m"))):
        _rate_points(ax, x + (j - 0.5) * 0.22, [t for t in tab if t["threshold_m"] == thr], col, lab)
    ax.set_xticks(x, [NAMES[v] for v in ORDER_])
    ax.set_ylim(0, 1.04)
    ax.set_ylabel("Landing success rate")
    ax.legend(loc="lower left", ncol=2, title="Touchdown within", title_fontsize=8)
    ax.set_title(f"{title_word}: success with Clopper–Pearson 95 % CI ({ntxt}, {LBL_G2})", fontsize=9,
                 color=INK, loc="left")
    save(fig, out, f"{prefix}_success", tab)

    tab2 = []
    fig, ax = plt.subplots(figsize=(7.2, 3.0))
    rng = np.random.default_rng(0)                  # jitter only (display), not data
    for i, v in enumerate(ORDER_):
        rs = [r for r in A if r["variant"] == v]
        e = np.array([f(r["touchdown_err_m"]) for r in rs])
        tab2 += [{"label": LBL_G2, "method": v, "seed": r["seed"], "touchdown_err_m": ee, "path": r["path"]}
                 for r, ee in zip(rs, e)]
        ax.scatter(i + rng.uniform(-0.15, 0.15, len(e)), e, s=12, color=C1, alpha=0.7, linewidths=0)
        ax.plot([i - 0.25, i + 0.25], [np.median(e)] * 2, color=INK, lw=2)
    for thr in (0.10, 0.30, 1.0):
        ax.axhline(thr, color=INK2, lw=0.8, ls="--")
        ax.text(len(ORDER_) - 0.45, thr, f"{thr:.2f} m", va="bottom", ha="right", fontsize=7, color=INK2)
    ax.set_yscale("log")
    ax.set_xticks(range(len(ORDER_)), [NAMES[v] for v in ORDER_])
    ax.set_ylabel("Touchdown error [m]")
    ax.set_title(f"{title_word}: touchdown error per run, bar = median ({ntxt}, {LBL_G2})", fontsize=9,
                 color=INK, loc="left")
    save(fig, out, f"{prefix}_error", tab2)

    meth = [v for v in ["hard_switch", "perception_aware", "small_only", "plnd_a_high"] if v in ORDER_]
    tab3 = []
    for v in meth:
        rs = [r for r in A if r["variant"] == v]
        n = len(rs)
        for name, fn in (("success <= 0.30 m", lambda r: r["success_30cm"] == "True"),
                         ("big miss > 1.0 m", lambda r: f(r["touchdown_err_m"]) > 1.0)):
            k = sum(fn(r) for r in rs)
            lo, hi = cp(k, n)
            tab3.append({"label": LBL_G2, "method": v, "outcome": name, "n": n, "k": k, "rate": k / n,
                         "ci95_lo": lo, "ci95_hi": hi})
    fig, axs = plt.subplots(1, 2, figsize=(7.2, 2.7), sharey=True)
    for ax, name in zip(axs, ("success <= 0.30 m", "big miss > 1.0 m")):
        t = [r for r in tab3 if r["outcome"] == name]
        _rate_points(ax, np.arange(len(meth)), t, C1, None)
        for i, r in enumerate(t):
            ax.text(i + 0.12, r["rate"], f"{r['k']}/{r['n']}", fontsize=7, color=INK2, va="center")
        ax.set_xticks(range(len(meth)), [NAMES[v] for v in meth], fontsize=8)
        ax.set_title("Touchdown within 0.30 m" if "0.30" in name else "Big miss: touchdown error > 1.0 m",
                     fontsize=9, color=INK, loc="left")
        ax.set_ylim(-0.02, 1.04)
    axs[0].set_ylabel("Rate (95 % CI)")
    fig.suptitle(f"{ntxt}, paired seeds, {LBL_G2}. Exact McNemar tests: see the README", fontsize=8, x=0.01,
                 ha="left", color=INK2)
    fig.tight_layout()
    save(fig, out, f"{prefix}_outcomes", tab3)


def fig_B(data, out):
    cells = [("certified 47.5° / 4 m", "hard_switch", [(15, "a_main_certified_G1"), (10, "B_rate_certified_G1_10"),
                                                       (5, "B_rate_certified_G1_5")], C1),
             ("naive 37° / 3 m", "hard_switch_naive37", [(15, "b_naive37_G1"), (10, "B_rate_naive37_G1_10"),
                                                        (5, "B_rate_naive37_G1_5")], C2)]
    tab = []
    for design, var, sets, _ in cells:
        for hz, b in sets:
            for r in rows(data / b / "batch.csv"):
                if r["variant"] == var and 301 <= int(r["seed"]) <= 320:
                    tab.append({"label": LBL_G1, "design": design, "rate_hz": hz, "batch": b, "seed": int(r["seed"]),
                                "git_commit": r["git_commit"], "touchdown_err_m": f(r["touchdown_err_m"]),
                                "detection_gap_s": detection_gap(run_dir(data / b, r)),
                                "note": "15 Hz: commit 4ffc2de, down 1440x1080" if hz == 15 else ""})
    fig, axs = plt.subplots(1, 2, figsize=(7.2, 2.8))
    rates = [15, 10, 5]
    for ax, key, yl in ((axs[0], "touchdown_err_m", "Touchdown error [m]"),
                        (axs[1], "detection_gap_s", "Detection gap [s]")):
        for j, (design, _, _, col) in enumerate(cells):
            for i, hz in enumerate(rates):
                y = np.array([t[key] for t in tab if t["design"] == design and t["rate_hz"] == hz])
                xx = i + (j - 0.5) * 0.32
                ax.scatter(xx + np.linspace(-0.08, 0.08, len(y)), y, s=9, color=col, alpha=0.75, linewidths=0,
                           label=design if (i == 0 and ax is axs[0]) else None)
                ax.plot([xx - 0.12, xx + 0.12], [np.median(y)] * 2, color=INK, lw=1.8)
        ax.set_xticks(range(3), ["15 Hz*", "10 Hz", "5 Hz"])
        ax.set_xlabel("Detector rate, both cameras")
        ax.set_ylabel(yl)
    axs[0].axhline(0.10, color=INK2, lw=0.8, ls="--")
    axs[0].legend(loc="upper left", fontsize=7)
    fig.suptitle(f"Hard switch, seeds 301–320 (n = 20 per cell, {LBL_G1}); bar = median. "
                 "*15 Hz: earlier commit, down 1440×1080", fontsize=8, x=0.01, ha="left", color=INK)
    fig.tight_layout()
    save(fig, out, "fig_B_rate", tab)


def fig_C(data, out, ref):
    C = {(r["variant"], int(r["seed"])): r for r in rows(data / "C_gpsfree_certified_G1" / "batch.csv")}
    G = {(r["variant"], int(r["seed"])): r for r in rows(data / ref / "batch.csv")}
    tab = []
    for v in ("hard_switch", "perception_aware"):
        for s in range(301, 321):
            if (v + "_gpsfree", s) in C and (v, s) in G:
                tab.append({"label": LBL_G1, "method": v, "seed": s, "gps_batch": ref,
                            "gps_commit": G[(v, s)]["git_commit"], "gpsfree_commit": C[(v + "_gpsfree", s)]["git_commit"],
                            "td_err_gps_m": f(G[(v, s)]["touchdown_err_m"]),
                            "td_err_gpsfree_m": f(C[(v + "_gpsfree", s)]["touchdown_err_m"])})
    fig, axs = plt.subplots(1, 2, figsize=(7.2, 2.8), sharey=True)
    for ax, v in zip(axs, ("hard_switch", "perception_aware")):
        t = [r for r in tab if r["method"] == v]
        for r in t:
            ax.plot([0, 1], [r["td_err_gps_m"], r["td_err_gpsfree_m"]], color=INK2, lw=0.6, alpha=0.5)
        for xx, key, col in ((0, "td_err_gps_m", C2), (1, "td_err_gpsfree_m", C1)):
            y = np.array([r[key] for r in t])
            ax.scatter([xx] * len(y), y, s=12, color=col, linewidths=0, zorder=3)
            ax.plot([xx - 0.15, xx + 0.15], [np.median(y)] * 2, color=INK, lw=2, zorder=4)
        ax.set_xticks([0, 1], ["GPS (G1)", "GPS-free\n(tag ext. nav)"])
        ax.set_xlim(-0.4, 1.4)
        ax.set_title(NAMES[v].replace("-\n", "-").replace("\n", " ") + f", n = {len(t)} pairs", fontsize=9, color=INK, loc="left")
    axs[0].set_ylabel("Touchdown error [m]")
    fig.suptitle(f"GPS-free vs GPS, same seeds ({LBL_G1}); bar = median", fontsize=8, x=0.01, ha="left", color=INK)
    fig.tight_layout()
    save(fig, out, "fig_C_gpsfree", tab)


def fig_D(data, out):
    cells = [("reference*", "a_main_certified_G1"), ("tag yaw 45°", "D_stress_tagyaw_45"),
             ("tag yaw 90°", "D_stress_tagyaw_90"), ("heading error\n±45°", "D_stress_headingerr_45"),
             ("start offset\n2.5 m", "D_stress_startoffset_2.5")]
    tab = []
    fig, ax = plt.subplots(figsize=(7.2, 2.8))
    for i, (name, b) in enumerate(cells):
        rs = [r for r in rows(data / b / "batch.csv") if r["variant"] == "hard_switch" and 301 <= int(r["seed"]) <= 310]
        e = np.array([f(r["touchdown_err_m"]) for r in rs])
        tab += [{"label": LBL_G1, "cell": name, "batch": b, "seed": r["seed"], "git_commit": r["git_commit"],
                 "touchdown_err_m": ee} for r, ee in zip(rs, e)]
        ax.scatter(i + np.linspace(-0.12, 0.12, len(e)), e, s=12, color=C2 if i == 0 else C1, alpha=0.8,
                   linewidths=0)
        ax.plot([i - 0.22, i + 0.22], [np.median(e)] * 2, color=INK, lw=2)
    ax.axhline(0.10, color=INK2, lw=0.8, ls="--")
    ax.set_xticks(range(len(cells)), [c[0] for c in cells])
    ax.set_ylabel("Touchdown error [m]")
    ax.set_ylim(0, None)
    ax.set_title(f"Stress cells, hard switch, seeds 301–310 (n = 10 per cell, {LBL_G1}); bar = median. "
                 "*earlier commit, down 1440×1080", fontsize=8, color=INK, loc="left")
    save(fig, out, "fig_D_stress", tab)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default=str(REPO / "data" / "batches"))
    ap.add_argument("--out", default=str(REPO / "results" / "figures_overnight_2026-11-28"))
    ap.add_argument("--c-ref", default="C_ref_gps_G1")
    ap.add_argument("--only", default="A,B,C,D")
    a = ap.parse_args()
    data, out = Path(a.data), Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    only = a.only.split(",")
    if "A" in only:
        fig_A(data, out)
    if "B" in only:
        fig_B(data, out)
    if "C" in only:
        fig_C(data, out, a.c_ref)
    if "D" in only:
        fig_D(data, out)
    if "FD" in only:                                         # Sunday-night batch 2026-11-29 (field design)
        fig_main_set(data, out, ["FD_main_G2"], "ArduPilot-SITL, G2", "fig_FD_G2", "Field design, G2")
        g1 = [b for b in ("FD_main_G1_core", "FD_main_G1_rest") if (data / b / "batch.csv").exists()]
        fig_main_set(data, out, g1, "ArduPilot-SITL, G1", "fig_FD_G1", "Field design, G1")
    print("wrote", sorted(p.name for p in out.iterdir()))


if __name__ == "__main__":
    main()
