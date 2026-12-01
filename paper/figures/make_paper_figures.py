#!/usr/bin/env python3
"""Paper data figures in the shared paper style (paper_style.py), drawn at their printed width.

  python paper/figures/make_paper_figures.py [--out paper/figures/corrected]

  fig_geometry          Fig. 4: hand-over geometry at the field design (theory; certificate code)
  fig_margin_vs_tilt    Fig. 5: size-aware margin vs effective front tilt (theory; certificate code)
  fig_tilt_sweep        Fig. 7: tilt sweep (ArduPilot-SITL; results/figures_certified_G1/fig_tilt_sweep.csv)
  fig_naive_vs_cert     Fig. 8: naive vs certified design (ArduPilot-SITL; results/figures_certified_G1/
                        fig_naive_vs_cert.csv)
  fig_FD_errors         Fig. 9: touchdown error per run, field design, (a) G2 (b) G1 (ArduPilot-SITL;
                        results/figures_field_design/fig_FD_G2_error.csv, fig_FD_G1_error.csv)
  fig_tracked_vs_blind  Fig. 10: tracked descent vs blind LAND (ArduPilot-SITL; results/tracked_descent_main/pairs.csv)
  fig_field_passes      Fig. 12: field hand-overs vs the certificate (field; results/field_2026-11-30/passes/passes.csv,
                        certificate from field/pad/field_design; the hand-carried run F01 is excluded as in the paper)
The data are the CSV outputs of analysis/campaign_figures.py, analysis/figures_overnight_2026_11_28.py and
analysis/field_figures.py (same values and, for the jittered scatter, the same seeded jitter).
"""
from __future__ import annotations

import argparse
import csv
import math
import sys
from pathlib import Path

import numpy as np
import yaml

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "analysis"))
sys.path.insert(0, str(REPO / "sim"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import paper_style as ps  # noqa: E402
from paper_style import C1, C2, C3, INK, INK2, plt  # noqa: E402
from himat_sim import geometry as geo  # noqa: E402

ps.apply()

# field design (sim nominal) values, results/certified_field_design/README.md (bench inputs)
BETA_D, ALPHA_NEAR, ALPHA_FAR = 23.9787, 23.9155, 25.5136
X_D, Z_D, X_F, Z_F = -0.02, -0.17, 0.20, -0.075
S_L, S_G, L_PAR, R_ACQ = 0.169, 0.75, -0.65, 7.0
MOUNT, H_APP = 49.0, 4.0
NAMES = {"hard_switch": "HiMAT\nhard switch", "perception_aware": "HiMAT\nperception-\naware",
         "small_only": "Small tag\nonly", "large_only": "Large tag\nonly", "plnd_a": "PLND-A\n(3 m)",
         "plnd_a_high": "PLND-A-high\n(6 m)"}
ORDER = list(NAMES)


def cert(h, theta):
    return geo.feasibility_full_tag(h, BETA_D, ALPHA_NEAR + ALPHA_FAR, theta, L_PAR, R_ACQ, S_L, S_G, x_down=X_D,
                                    z_down=Z_D, x_front=X_F, z_front=Z_F, alpha_near_deg=ALPHA_NEAR,
                                    alpha_far_deg=ALPHA_FAR)


def rows(p):
    return list(csv.DictReader(open(p)))


# ------------------------------------------------------------------ Fig. 4
def fig_geometry():
    """Vehicle at the hand-over instant where the landing tag first fits the down view; x along travel, landing tag at
    0. The double arrow spans exactly the m_full interval: from the near edge of the front-camera footprint to the
    near edge of the guidance tag."""
    h = H_APP
    m = cert(h, MOUNT)["overlap_margin_full_tag_m"]
    near_d = X_D + (h + Z_D) * math.tan(math.radians(BETA_D)) - S_L / 2
    xv = -near_d
    fig, ax = ps.figure(0.75, 3.0)
    ax.grid(False)
    gx = -L_PAR
    ax.plot([-S_L / 2, S_L / 2], [0, 0], color=C2, lw=5, solid_capstyle="butt")
    ax.plot([gx - S_G / 2, gx + S_G / 2], [0, 0], color=C1, lw=5, solid_capstyle="butt")
    ax.text(-0.12, -0.14, "landing tag ID 1\n(0.169 m)", ha="right", va="top", color=INK)
    ax.text(gx + S_G / 2 + 0.05, -0.14, "guidance tag ID 0\n(0.75 m)", ha="left", va="top", color=INK)
    ax.axhline(0, color=INK2, lw=0.6)
    ax.plot([xv - 0.25, xv + 0.25], [h, h], color=INK, lw=3, solid_capstyle="round")
    ax.text(xv - 0.32, h, "vehicle", ha="right", va="center", color=INK)
    cd = np.array([xv + X_D, h + Z_D])
    ax.plot([cd[0], S_L / 2], [cd[1], 0], color=C2, lw=1.0, ls="--")
    ax.plot([cd[0], cd[0]], [cd[1], 0], color=C2, lw=0.6, ls=":")
    ax.text(cd[0] + 0.07, 2.05, r"$\beta_d$", color=INK, fontsize=9)
    cf = np.array([xv + X_F, h + Z_F])
    th, an = math.radians(MOUNT), math.radians(ALPHA_NEAR)
    for ang, ls, lw in ((th, ":", 0.8), (th + an, "--", 1.0)):
        L = cf[1] / math.sin(ang)
        ax.plot([cf[0], cf[0] + L * math.cos(ang)], [cf[1], 0], color=C1, lw=lw, ls=ls)
    x_near_f = cf[0] + cf[1] / math.tan(th + an)
    x_g_near = gx - S_G / 2
    y_arr = 0.32
    ax.annotate("", xy=(x_g_near, y_arr), xytext=(x_near_f, y_arr),
                arrowprops=dict(arrowstyle="<->", color=INK, lw=0.8, shrinkA=0, shrinkB=0, mutation_scale=7))
    xm = 0.5 * (x_near_f + x_g_near)
    ax.annotate(r"$m_\mathrm{full}$ = %.2f m" % m, xy=(xm, y_arr + 0.03), xytext=(-0.30, 1.0),
                ha="left", va="bottom", fontsize=FS_ANN, color=INK,
                arrowprops=dict(arrowstyle="-", color=INK, lw=0.5, shrinkA=2, shrinkB=0))
    ax.text(cf[0] + 0.95, h + 0.02, "front camera: optical axis (dotted,\n" + r"tilt $\theta$ = 49°), near image edge "
            "(dashed)", color=INK, va="bottom", ha="left")
    ax.text(cd[0] - 0.12, 1.55, "down camera:\nforward image\nedge (dashed)", color=INK, ha="right", va="top")
    ax.annotate("", xy=(xv - 1.8, h), xytext=(xv - 1.8, 0), arrowprops=dict(arrowstyle="<->", color=INK2, lw=0.7,
                                                                           shrinkA=0, shrinkB=0))
    ax.text(xv - 1.72, 2.3, r"$h$ = %.1f m" % h, ha="left", va="center", color=INK)
    ax.annotate("direction of travel", xy=(xv + 1.15, h + 0.55), xytext=(xv - 0.55, h + 0.55), color=INK,
                va="center", ha="right", arrowprops=dict(arrowstyle="->", color=INK2, lw=0.8))
    ax.set_xlim(xv - 2.05, 3.3)
    ax.set_ylim(-0.75, h + 0.85)
    ax.set_xlabel("Along-track position relative to the landing-tag center [m]")
    ax.set_yticks([])
    ax.spines["left"].set_visible(False)
    rep = ps.save(fig, "fig_geometry", OUT)
    rep["m_full_m"] = m
    rep["arrow_endpoints_x_m"] = [round(x_near_f, 4), round(x_g_near, 4)]
    rep["arrow_span_m"] = round(x_g_near - x_near_f, 4)
    return rep


FS_ANN = 8


# ------------------------------------------------------------------ Fig. 5
def fig_margin_vs_tilt():
    tilts = np.arange(38.0, 58.01, 0.1)
    fig, ax = ps.figure(0.69, 2.9)
    for h, col, lab in ((3.0, C3, "h = 3.0 m"), (3.5, C2, "h = 3.5 m"), (4.0, C1, "h = 4.0 m (field design)")):
        ax.plot(tilts, [cert(h, t)["overlap_margin_full_tag_m"] for t in tilts], color=col, lw=2, label=lab)
    ax.axhline(0.20, color=INK2, lw=0.8, ls="--")
    ax.axhline(0, color=INK2, lw=0.6)
    ax.axvspan(MOUNT - 3, MOUNT + 3, color=C1, alpha=0.08, lw=0)
    ax.axvline(MOUNT, color=INK2, lw=0.8, ls=":")
    ax.set_xlabel(r"Effective front tilt $\theta$ [deg]")
    ax.set_ylabel(r"Size-aware margin $m_\mathrm{full}$ [m]")
    h_, l_ = ax.get_legend_handles_labels()
    ps.shared_legend_top(fig, h_, l_)
    ps.threshold_label(ax, 0.20, "C1 requirement\n0.20 m")
    y0 = ax.get_ylim()[0]
    ax.text(MOUNT + 3.2, y0 + 0.04, "mount 49.0°\n±3° effective-tilt band", color=INK, va="bottom")
    return ps.save(fig, "fig_margin_vs_tilt", OUT)


# ------------------------------------------------------------------ Fig. 7
def fig_tilt_sweep():
    tab = rows(REPO / "results/figures_certified_G1/fig_tilt_sweep.csv")
    f = lambda r, k: float(r[k])
    t = np.array([f(r, "mount_tilt_deg") for r in tab])
    lo_e, hi_e = f(tab[0], "theta_min_full_deg"), f(tab[0], "theta_max_full_deg")
    nominal = 47.5
    geo_kw = dict(h=4.0, beta_d_deg=22.49, alpha_f_deg=53.13, L_par=-0.65, R_acq=8.0, s_landing=0.169,
                  s_guidance=0.75, x_down=0.0, z_down=-0.05, x_front=0.15, z_front=-0.03)
    tt = np.linspace(35, 56, 200)
    m = [geo.feasibility_full_tag(theta_deg=x, **geo_kw)["overlap_margin_full_tag_m"] for x in tt]
    fig, axs = ps.figure(0.5, 5.6, nrows=4, sharex=True)
    axs[0].plot(tt, m, color=C1, lw=2)
    axs[0].axhline(0, color=INK2, lw=0.8)
    axs[0].set_ylabel("Predicted\nmargin $m_\\mathrm{full}$ [m]")
    eb = dict(fmt="o", ms=4, color=C1, elinewidth=1.2, capsize=0)
    axs[1].errorbar(t, [f(r, "covis_obs_median_s") for r in tab],
                    yerr=[[f(r, "covis_obs_median_s") - f(r, "covis_obs_min_s") for r in tab],
                          [f(r, "covis_obs_max_s") - f(r, "covis_obs_median_s") for r in tab]], **eb)
    axs[1].set_ylabel("Observed\nco-visibility [s]")
    axs[2].errorbar(t, [f(r, "search_time_median_s") for r in tab],
                    yerr=[[0] * len(tab), [f(r, "search_time_max_s") - f(r, "search_time_median_s") for r in tab]],
                    **eb)
    axs[2].set_ylabel("Time to acquire\nguidance tag [s]")
    axs[3].errorbar(t, [f(r, "succ10_rate") for r in tab],
                    yerr=[[f(r, "succ10_rate") - f(r, "succ10_ci95_lo") for r in tab],
                          [f(r, "succ10_ci95_hi") - f(r, "succ10_rate") for r in tab]], **eb)
    axs[3].set_ylim(0, 1.12)
    axs[3].set_ylabel("Success\n≤ 0.10 m")
    axs[3].set_xlabel("Front-camera mount tilt [deg]\n(h_app 4 m, start 8 m from\nguidance tag)")
    for ax in axs:
        ax.axvspan(lo_e, hi_e, color=C1, alpha=0.07, lw=0)
        ax.axvline(nominal, color=INK2, lw=0.8, ls=":")
    axs[0].set_ylim(min(m) - 0.15, max(m) + 0.75)
    axs[0].text(lo_e + 0.3, max(m) + 0.7, "predicted\nsize-aware\nwindow", color=INK, va="top")
    axs[0].text(nominal - 0.3, min(m) - 0.1, "nominal", color=INK, ha="right", va="bottom")
    axs[0].set_title("Tilt sweep, hard switch, n = 20 per tilt\n(ArduPilot-SITL, G1). Bars: range\n"
                     "(co-visibility), max (time),\n95 % CI (success)", loc="left")
    return ps.save(fig, "fig_tilt_sweep", OUT)


# ------------------------------------------------------------------ Fig. 8
def fig_naive_vs_cert():
    tab = rows(REPO / "results/figures_certified_G1/fig_naive_vs_cert.csv")
    designs = ("naive 37° / 3 m", "certified 47.5° / 4 m")
    fig, axs = ps.figure(1.0, 2.9, ncols=3)
    for ax, key, yl in ((axs[0], "covis_observed_s", "Observed co-visibility [s]"),
                        (axs[1], "detection_gap_s", "Detection gap [s]"),
                        (axs[2], "touchdown_err_m", "Touchdown error [m]")):
        for i, v in enumerate(("hard_switch", "perception_aware")):
            for j, (dsg, col) in enumerate(zip(designs, (C2, C1))):
                y = np.array([float(t[key]) for t in tab if t["method"] == v and t["design"] == dsg])
                xx = i + (j - 0.5) * 0.35
                ax.scatter(xx + np.linspace(-0.08, 0.08, len(y)), y, s=9, color=col, alpha=0.75, linewidths=0,
                           label=dsg if (i == 0 and ax is axs[0]) else None)
                ax.plot([xx - 0.12, xx + 0.12], [np.median(y)] * 2, color=INK, lw=1.8)
        ax.set_xticks([0, 1], ["Hard\nswitch", "Perception-\naware"])
        ax.set_ylabel(yl)
    axs[2].axhline(0.10, color=INK2, lw=0.8, ls="--")
    h_, l_ = axs[0].get_legend_handles_labels()
    ps.title_legend_top(fig, "Naive vs certified design, seeds 301–320 paired (n = 20 per cell, ArduPilot-SITL, G1)",
                        h_, l_)
    return ps.save(fig, "fig_naive_vs_cert", OUT)


# ------------------------------------------------------------------ Fig. 9
def fig_fd_errors():
    fig, axs = ps.figure(0.85, 5.4, nrows=2)
    for ax, lvl, lab in zip(axs, ("G2", "G1"), ("(a)", "(b)")):
        tab = rows(REPO / f"results/figures_field_design/fig_FD_{lvl}_error.csv")
        order = [v for v in ORDER if any(r["method"] == v for r in tab)]
        rng = np.random.default_rng(0)                  # jitter only (display), as in figures_overnight_2026_11_28.py
        for i, v in enumerate(order):
            e = np.array([float(r["touchdown_err_m"]) for r in tab if r["method"] == v])
            ax.scatter(i + rng.uniform(-0.15, 0.15, len(e)), e, s=12, color=C1, alpha=0.7, linewidths=0)
            ax.plot([i - 0.25, i + 0.25], [np.median(e)] * 2, color=INK, lw=2)
        for thr in (0.10, 0.30, 1.0):
            ax.axhline(thr, color=INK2, lw=0.8, ls="--")
            ps.threshold_label(ax, thr, f"{thr:.2f} m")
        ax.set_yscale("log")
        ax.set_xticks(range(len(order)), [NAMES[v] for v in order])
        ax.set_ylabel("Touchdown error [m]")
        ax.set_title(f"{lab} Field design, {lvl}: touchdown error per run, bar = median\n(n = 30 per method, "
                     f"ArduPilot-SITL, {lvl})", loc="left")
    return ps.save(fig, "fig_FD_errors", OUT)


# ------------------------------------------------------------------ Fig. 10
def fig_tracked_vs_blind():
    data = rows(REPO / "results/tracked_descent_main/pairs.csv")
    meth = [("hard_switch", "HiMAT hard switch", C1, "o"), ("perception_aware", "HiMAT perception-aware", C2, "s"),
            ("small_only", "small-only", C3, "^")]
    fig, axs = ps.figure(0.75, 3.3, ncols=2, sharex=True, sharey=True)
    for ax, g in zip(axs, ("G1", "G2")):
        ns = set()
        for m, lab, col, mk in meth:
            rr = [r for r in data if r["gps"] == g and r["method"] == m and r["td_err_tracked_m"] and r["td_err_blind_m"]]
            x = np.array([float(r["td_err_blind_m"]) for r in rr])
            y = np.array([float(r["td_err_tracked_m"]) for r in rr])
            ax.scatter(x, y, s=16, color=col, marker=mk, alpha=0.8, linewidths=0.4, edgecolors="white",
                       label=lab)
            ns.add(len(rr))
        lim = (0.003, 2.0)
        ax.plot(lim, lim, color=INK2, lw=0.8)
        for v in (0.10, 0.30):
            ax.axhline(v, color=INK2, lw=0.6, ls="--")
            ax.axvline(v, color=INK2, lw=0.6, ls="--")
        ax.set_xscale("log")
        ax.set_yscale("log")
        ax.set_xlim(*lim)
        ax.set_ylim(*lim)
        ax.set_title(f"{g} (ArduPilot-SITL,\nn = {ns.pop()} per method)", loc="left")
        ax.text(0.0036, 1.75, "below the\ndiagonal:\ntracked descent\nbetter", color=INK, va="top")
    axs[0].set_ylabel("Touchdown error,\ntracked descent [m]")
    h_, l_ = axs[1].get_legend_handles_labels()
    fig.supxlabel("Touchdown error, blind LAND from 0.8 m [m]", fontsize=ps.FS_LABEL)
    ps.title_legend_top(fig, None, h_, l_, title_lines=0)
    return ps.save(fig, "fig_tracked_vs_blind", OUT)


# ------------------------------------------------------------------ Fig. 12
def fig_field_passes():
    import field_passes as FP
    world = REPO / "field/pad/field_design"
    lay = yaml.safe_load(open(world / "layout.yaml"))
    cams = yaml.safe_load(open(world / "cameras.yaml"))
    mount = float(cams["front"]["tilt_deg"])
    passes = [p for p in rows(REPO / "results/field_2026-11-30/passes/passes.csv") if p["run"] != "2026-11-30_F01_observe"]
    num = lambda r, k: float(r[k]) if r.get(k) not in (None, "") else None
    hs = np.linspace(1.5, 5.0, 80)
    fig, ax = ps.figure(0.69, 3.6)
    lo = [FP.certificate(lay, cams, h, mount - 3) for h in hs]
    hi = [FP.certificate(lay, cams, h, mount + 3) for h in hs]
    ax.fill_between(hs, lo, hi, color=C1, alpha=0.12, lw=0, label=f"certificate, mount {mount:.1f} $\\pm$ 3 deg")
    ax.plot(hs, [FP.certificate(lay, cams, h, mount) for h in hs], color=C1, lw=1.6)
    ax.axhline(0, color=INK2, lw=0.7)
    groups = (("command", C2, "o", "approach of autonomous runs"), ("manual", C3, "^", "observe-mode passes"))
    for kind, col, mk, lab in groups:
        sel = [p for p in passes if (p.get("run_kind") == "command") == (kind == "command")
               and num(p, "observed_overlap_m") is not None and num(p, "h_flown_m") is not None]
        h = [num(p, "h_flown_m") for p in sel]
        ax.scatter(h, [num(p, "observed_overlap_m") for p in sel], s=20, color=col, marker=mk, edgecolors="white",
                   linewidths=0.5, zorder=3, label=f"observed, {lab} (n = {len(sel)})")
        pr = [num(p, "pred_m_full_at_flown_m") for p in sel]
        ax.scatter(h, pr, s=20, facecolors="none", edgecolors=col, marker=mk, linewidths=0.8, zorder=3,
                   label="certificate at the pass's own $\\theta_\\mathrm{eff}$")
        for x, a, b in zip(h, [num(p, "observed_overlap_m") for p in sel], pr):
            if b is not None:
                ax.plot([x, x], [a, b], color=col, lw=0.5, alpha=0.6)
    ax.set_xlabel("Flown height above the tag plane (tag-derived) [m]")
    ax.set_ylabel("Overlap (> 0) / gap (< 0) along track [m]")
    ax.set_title("Hand-over co-visibility (field)", loc="left", pad=74)
    ax.legend(loc="lower left", bbox_to_anchor=(0.0, 1.03), ncol=1, borderaxespad=0.0)
    return ps.save(fig, "fig_field_passes", OUT)


OUT = ps.OUT


def main():
    global OUT
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ps.OUT))
    ap.add_argument("--only", nargs="*")
    a = ap.parse_args()
    OUT = Path(a.out)
    funcs = {"fig_geometry": fig_geometry, "fig_margin_vs_tilt": fig_margin_vs_tilt, "fig_tilt_sweep": fig_tilt_sweep,
             "fig_naive_vs_cert": fig_naive_vs_cert, "fig_FD_errors": fig_fd_errors,
             "fig_tracked_vs_blind": fig_tracked_vs_blind, "fig_field_passes": fig_field_passes}
    for k, fn in funcs.items():
        if a.only and k not in a.only:
            continue
        r = fn()
        print(k, "overlaps:", r["overlaps"] or "none", "size:", r["printed_size_in"],
              {kk: r[kk] for kk in r if kk.startswith(("m_full", "arrow"))})


if __name__ == "__main__":
    main()
