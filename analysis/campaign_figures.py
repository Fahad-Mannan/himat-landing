#!/usr/bin/env python3
"""Paper figures for the certified overnight campaign (label ArduPilot-SITL); PNG + PDF + CSV per figure.

  analysis/campaign_figures.py --data data/batches --out results/figures_certified_G1

Reads only batch.csv / events.json / tags.csv of the runs in data/batches (git-ignored); every plotted number is
written to the figure's CSV. Figures:
  fig_main_success     success <= 0.10 / 0.30 m per method with Clopper-Pearson 95 % CIs (n = 30 each)
  fig_main_error       touchdown error per run per method (log scale) with median
  fig_naive_vs_cert    detection gap (first down ID 1 - last front ID 0 before it) and touchdown error,
                       naive 37 deg / 3 m vs certified 47.5 deg / 4 m, seeds 301-320, paired
  fig_tilt_sweep       per mount tilt (h 4 m, R 8 m, hard_switch, seeds 301-320): predicted size-aware margin,
                       observed co-visibility, search time to first guidance acquisition, success <= 0.10 m
  fig_large_only       large-only: horizontal error at the start of blind bridging vs at LAND entry (per run)
"""
from __future__ import annotations

import argparse
import csv
import glob
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "sim"))
sys.path.insert(0, str(REPO / "analysis"))
from himat_sim import geometry as geo  # noqa: E402
from campaign_report import cp  # noqa: E402

C1, C2, INK, INK2, GRID = "#257de0", "#f47230", "#191919", "#666666", "#e6e6e6"
ORDER = ["hard_switch", "perception_aware", "small_only", "large_only", "plnd_a", "plnd_a_high"]
NAMES = {"hard_switch": "HiMAT\nhard switch", "perception_aware": "HiMAT\nperception-\naware",
         "small_only": "Small tag\nonly", "large_only": "Large tag\nonly", "plnd_a": "PLND-A\n(3 m)",
         "plnd_a_high": "PLND-A-high\n(6 m)"}
TILTS_C = [37, 40.5, 43.5, 49.5, 52.5, 55]
NOMINAL = 47.5
LABEL = "ArduPilot-SITL, G1"

plt.rcParams.update({"font.size": 9, "axes.edgecolor": INK2, "axes.labelcolor": INK, "xtick.color": INK2,
                     "ytick.color": INK2, "axes.spines.top": False, "axes.spines.right": False,
                     "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6, "axes.axisbelow": True,
                     "legend.frameon": False, "savefig.dpi": 200, "pdf.fonttype": 42})


def rows(p):
    return list(csv.DictReader(open(p)))


def f(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return float("nan")


def save(fig, out, name, table):
    fig.savefig(out / f"{name}.png", bbox_inches="tight")
    fig.savefig(out / f"{name}.pdf", bbox_inches="tight")
    plt.close(fig)
    keys = list(dict.fromkeys(k for r in table for k in r))
    with open(out / f"{name}.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=keys)
        w.writeheader()
        w.writerows(table)


def run_dir(batch_dir, row):
    return batch_dir / "runs" / row["run_id"]


def tag_times(d):
    fr, dn = [], []
    for r in csv.DictReader(open(d / "tags.csv")):
        if r["camera"] == "front" and r["tag_id"] == "0":
            fr.append(float(r["t"]))
        elif r["camera"] == "down" and r["tag_id"] == "1":
            dn.append(float(r["t"]))
    return fr, dn


def detection_gap(d):
    fr, dn = tag_times(d)
    if not fr or not dn:
        return float("nan")
    t1 = min(dn)
    before = [t for t in fr if t <= t1]
    return t1 - max(before) if before else float("nan")


def search_time(d):
    ev = json.load(open(d / "events.json"))
    tc = next(e["t"] for e in ev if e.get("phase") == "CORE")
    ta = next((e["t"] for e in ev if e.get("frm") == "SEARCH_GUIDANCE" and e.get("to") == "APPROACH"), float("nan"))
    return ta - tc


def fig_main(data, out):
    A = rows(data / "a_main_certified_G1" / "batch.csv")
    tab = []
    for v in ORDER:
        rs = [r for r in A if r["variant"] == v]
        n = len(rs)
        for thr, key in ((0.10, "success_10cm"), (0.30, "success_30cm")):
            k = sum(r[key] == "True" for r in rs)
            lo, hi = cp(k, n)
            tab.append({"label": LABEL, "method": v, "threshold_m": thr, "n": n, "k": k, "rate": k / n,
                        "ci95_lo": lo, "ci95_hi": hi})
    fig, ax = plt.subplots(figsize=(7.2, 3.0))
    x = np.arange(len(ORDER))
    for j, (thr, col, lab) in enumerate(((0.10, C1, "≤ 0.10 m"), (0.30, C2, "≤ 0.30 m"))):
        t = [r for r in tab if r["threshold_m"] == thr]
        rate = np.array([r["rate"] for r in t])
        err = np.array([[r["rate"] - r["ci95_lo"], r["ci95_hi"] - r["rate"]] for r in t]).T
        ax.errorbar(x + (j - 0.5) * 0.22, rate, yerr=err, fmt="o", ms=5, color=col, ecolor=col, elinewidth=1.4,
                    capsize=0, label=lab)
    ax.set_xticks(x, [NAMES[v] for v in ORDER])
    ax.set_ylim(0, 1.04)
    ax.set_ylabel("Landing success rate")
    ax.legend(loc="lower left", ncol=2, title="Touchdown within", title_fontsize=8)
    ax.set_title(f"Success with Clopper–Pearson 95 % CI (n = 30 per method, {LABEL})", fontsize=9, color=INK,
                 loc="left")
    save(fig, out, "fig_main_success", tab)

    tab2 = []
    fig, ax = plt.subplots(figsize=(7.2, 3.0))
    rng = np.random.default_rng(0)                  # jitter only (display), not data
    for i, v in enumerate(ORDER):
        rs = [r for r in A if r["variant"] == v]
        e = np.array([f(r["touchdown_err_m"]) for r in rs])
        for r, ee in zip(rs, e):
            tab2.append({"label": LABEL, "method": v, "seed": r["seed"], "touchdown_err_m": ee})
        ax.scatter(i + rng.uniform(-0.15, 0.15, len(e)), e, s=12, color=C1, alpha=0.7, linewidths=0)
        ax.plot([i - 0.25, i + 0.25], [np.median(e)] * 2, color=INK, lw=2)
    for thr in (0.10, 0.30):
        ax.axhline(thr, color=INK2, lw=0.8, ls="--")
        ax.text(len(ORDER) - 0.45, thr, f"{thr:.2f} m", va="bottom", ha="right", fontsize=7, color=INK2)
    ax.set_yscale("log")
    ax.set_xticks(range(len(ORDER)), [NAMES[v] for v in ORDER])
    ax.set_ylabel("Touchdown error [m]")
    ax.set_title(f"Touchdown error per run, bar = median (n = 30 per method, {LABEL})", fontsize=9, color=INK,
                 loc="left")
    save(fig, out, "fig_main_error", tab2)


def fig_naive(data, out):
    A = rows(data / "a_main_certified_G1" / "batch.csv")
    B = rows(data / "b_naive37_G1" / "batch.csv")
    tab = []
    for v in ("hard_switch", "perception_aware"):
        for design, R, bd, var in (("certified 47.5° / 4 m", A, "a_main_certified_G1", v),
                                    ("naive 37° / 3 m", B, "b_naive37_G1", v + "_naive37")):
            for r in R:
                if r["variant"] == var and 301 <= int(r["seed"]) <= 320:
                    d = run_dir(data / bd, r)
                    tab.append({"label": LABEL, "method": v, "design": design, "seed": int(r["seed"]),
                                "detection_gap_s": detection_gap(d), "covis_observed_s": f(r["covis_observed_s"]),
                                "covis_pred_in_fov_s": f(r["covis_pred_in_fov_s"]),
                                "touchdown_err_m": f(r["touchdown_err_m"]), "success_10cm": r["success_10cm"]})
    fig, axs = plt.subplots(1, 3, figsize=(7.2, 2.6))
    designs = ("naive 37° / 3 m", "certified 47.5° / 4 m")
    for ax, key, yl in ((axs[0], "covis_observed_s", "Observed co-visibility [s]"),
                        (axs[1], "detection_gap_s", "Detection gap [s]"),
                        (axs[2], "touchdown_err_m", "Touchdown error [m]")):
        for i, v in enumerate(("hard_switch", "perception_aware")):
            for j, (dsg, col) in enumerate(zip(designs, (C2, C1))):
                y = np.array([t[key] for t in tab if t["method"] == v and t["design"] == dsg])
                xx = i + (j - 0.5) * 0.35
                ax.scatter(xx + np.linspace(-0.08, 0.08, len(y)), y, s=9, color=col, alpha=0.75, linewidths=0,
                           label=dsg if (i == 0 and ax is axs[0]) else None)
                ax.plot([xx - 0.12, xx + 0.12], [np.median(y)] * 2, color=INK, lw=1.8)
        ax.set_xticks([0, 1], ["Hard\nswitch", "Perception-\naware"])
        ax.set_ylabel(yl)
    axs[2].axhline(0.10, color=INK2, lw=0.8, ls="--")
    axs[0].legend(loc="upper left", fontsize=7)
    fig.suptitle(f"Naive vs certified design, seeds 301–320 paired (n = 20 per cell, {LABEL})", fontsize=9,
                 x=0.01, ha="left", color=INK)
    fig.tight_layout()
    save(fig, out, "fig_naive_vs_cert", tab)


def fig_tilt(data, out):
    tab = []
    pts = [(t, data / f"c_tilt_sweep_certified_G1_{t:g}", "hard_switch") for t in TILTS_C]
    pts.append((NOMINAL, data / "a_main_certified_G1", "hard_switch"))
    for tilt, bd, var in sorted(pts):
        rs = [r for r in rows(bd / "batch.csv") if r["variant"] == var and 301 <= int(r["seed"]) <= 320]
        n = len(rs)
        k = sum(r["success_10cm"] == "True" for r in rs)
        lo, hi = cp(k, n)
        cov = np.array([f(r["covis_observed_s"]) for r in rs])
        st = np.array([search_time(run_dir(bd, r)) for r in rs])
        geo_kw = dict(h=4.0, beta_d_deg=22.49, alpha_f_deg=53.13, L_par=-0.65, R_acq=8.0, s_landing=0.169,
                      s_guidance=0.75, x_down=0.0, z_down=-0.05, x_front=0.15, z_front=-0.03)
        full = geo.feasibility_full_tag(theta_deg=tilt, **geo_kw)
        tab.append({"label": LABEL, "mount_tilt_deg": tilt, "batch": bd.name, "n": n,
                    "pred_margin_full_tag_m": round(full["overlap_margin_full_tag_m"], 4),
                    "pred_margin_full_tag_m_minus3": round(geo.feasibility_full_tag(theta_deg=tilt - 3, **geo_kw)
                                                           ["overlap_margin_full_tag_m"], 4),
                    "theta_min_full_deg": round(full["theta_min_full_tag_deg"], 2),
                    "theta_max_full_deg": round(full["theta_max_full_tag_deg"], 2),
                    "covis_obs_median_s": float(np.median(cov)), "covis_obs_min_s": float(cov.min()),
                    "covis_obs_max_s": float(cov.max()), "runs_covis_zero": int(np.sum(cov == 0)),
                    "search_time_median_s": float(np.median(st)), "search_time_max_s": float(st.max()),
                    "succ10_k": k, "succ10_rate": k / n, "succ10_ci95_lo": lo, "succ10_ci95_hi": hi,
                    "td_err_median_m": float(np.median([f(r["touchdown_err_m"]) for r in rs]))})
    t = np.array([r["mount_tilt_deg"] for r in tab])
    lo_e, hi_e = tab[0]["theta_min_full_deg"], tab[0]["theta_max_full_deg"]
    fig, axs = plt.subplots(4, 1, figsize=(4.6, 6.6), sharex=True)
    tt = np.linspace(35, 56, 200)
    m = [geo.feasibility_full_tag(theta_deg=x, h=4.0, beta_d_deg=22.49, alpha_f_deg=53.13, L_par=-0.65, R_acq=8.0,
                                  s_landing=0.169, s_guidance=0.75, x_down=0.0, z_down=-0.05, x_front=0.15,
                                  z_front=-0.03)["overlap_margin_full_tag_m"] for x in tt]
    axs[0].plot(tt, m, color=C1, lw=2)
    axs[0].axhline(0, color=INK2, lw=0.8)
    axs[0].set_ylabel("Predicted\nmargin m_full [m]")
    axs[1].errorbar(t, [r["covis_obs_median_s"] for r in tab],
                    yerr=[[r["covis_obs_median_s"] - r["covis_obs_min_s"] for r in tab],
                          [r["covis_obs_max_s"] - r["covis_obs_median_s"] for r in tab]],
                    fmt="o", ms=5, color=C1, elinewidth=1.2, capsize=0)
    axs[1].set_ylabel("Observed\nco-visibility [s]")
    axs[2].errorbar(t, [r["search_time_median_s"] for r in tab],
                    yerr=[[0] * len(tab), [r["search_time_max_s"] - r["search_time_median_s"] for r in tab]],
                    fmt="o", ms=5, color=C1, elinewidth=1.2, capsize=0)
    axs[2].set_ylabel("Time to acquire\nguidance tag [s]")
    axs[3].errorbar(t, [r["succ10_rate"] for r in tab],
                    yerr=[[r["succ10_rate"] - r["succ10_ci95_lo"] for r in tab],
                          [r["succ10_ci95_hi"] - r["succ10_rate"] for r in tab]],
                    fmt="o", ms=5, color=C1, elinewidth=1.2, capsize=0)
    axs[3].set_ylim(0, 1.05)
    axs[3].set_ylabel("Success\n≤ 0.10 m")
    axs[3].set_xlabel("Front-camera mount tilt [deg] (h_app 4 m, start 8 m from guidance tag)")
    for ax in axs:
        ax.axvspan(lo_e, hi_e, color=C1, alpha=0.07, lw=0)
        ax.axvline(NOMINAL, color=INK2, lw=0.8, ls=":")
    axs[0].text(lo_e + 0.3, max(m) * 0.92, "predicted size-aware window", fontsize=7, color=INK2)
    axs[0].text(NOMINAL + 0.3, min(m), "nominal", fontsize=7, color=INK2)
    axs[0].set_title(f"Tilt sweep, hard switch, n = 20 per tilt ({LABEL})\nBars: range (co-visibility), "
                     "max (time), 95 % CI (success)", fontsize=8, loc="left", color=INK)
    fig.tight_layout()
    save(fig, out, "fig_tilt_sweep", tab)


def fig_large_only(data, out):
    bd = data / "a_main_certified_G1"
    tab = []
    for r in rows(bd / "batch.csv"):
        if r["variant"] != "large_only":
            continue
        d = run_dir(bd, r)
        s = json.load(open(d / "summary.json"))["metrics"]
        gt = np.array([[float(x) for x in row] for row in list(csv.reader(open(d / "gt.csv")))[1:]])
        ev = json.load(open(d / "events.json"))
        tb = next(e["t"] for e in ev if e.get("event") == "descend_bridge_on_track")
        tl = next(e["t"] for e in ev if e.get("to") == "LAND")
        p_land = gt[np.searchsorted(gt[:, 0], s["touchdown_t"]), 1:3] - np.array(s["touchdown_err_xy_m"])
        e_b = float(np.linalg.norm(gt[np.searchsorted(gt[:, 0], tb), 1:3] - p_land))
        e_l = float(np.linalg.norm(gt[np.searchsorted(gt[:, 0], tl), 1:3] - p_land))
        tab.append({"label": LABEL, "seed": int(r["seed"]), "err_bridge_start_m": e_b, "err_land_entry_m": e_l,
                    "bridge_duration_s": tl - tb, "touchdown_err_m": f(r["touchdown_err_m"]),
                    "gps_err_injected_rms_m": f(r["gps_err_injected_rms_m"])})
    fig, ax = plt.subplots(figsize=(3.6, 2.8))
    for r in tab:
        ax.plot([0, 1], [r["err_bridge_start_m"], r["err_land_entry_m"]], color=C1, lw=0.8, alpha=0.6)
    ax.scatter([0] * len(tab), [r["err_bridge_start_m"] for r in tab], s=10, color=C1)
    ax.scatter([1] * len(tab), [r["err_land_entry_m"] for r in tab], s=10, color=C1)
    ax.set_xticks([0, 1], ["Guidance tag\nleaves both views", "LAND entry\n(h 0.4 m)"])
    ax.set_xlim(-0.3, 1.3)
    ax.set_ylabel("Horizontal error [m] (ground truth)")
    ax.set_title(f"Large-only: blind bridging, n = 30 ({LABEL})", fontsize=8, loc="left", color=INK)
    save(fig, out, "fig_large_only", tab)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default=str(REPO / "data" / "batches"))
    ap.add_argument("--out", default=str(REPO / "results" / "figures_certified_G1"))
    a = ap.parse_args()
    data, out = Path(a.data), Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    fig_main(data, out)
    fig_naive(data, out)
    fig_tilt(data, out)
    fig_large_only(data, out)
    print("wrote", sorted(p.name for p in out.iterdir()))


if __name__ == "__main__":
    main()
