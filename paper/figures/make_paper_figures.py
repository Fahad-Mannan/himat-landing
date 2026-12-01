#!/usr/bin/env python3
"""Paper figures (vector PDF + PNG preview) for paper/himat_aiaa.tex.

  python paper/figures/make_paper_figures.py

New figures, computed here from committed results / the certificate code:
  fig_geometry          side view of the hand-over geometry with the field-design values (theory)
  fig_margin_vs_tilt    size-aware margin m_full vs front mount tilt at h_app 3.0 / 3.5 / 4.0 m, C1 band (theory;
                        bench camera calibration and lever arms, sim tag 0.169 m)
  fig_tracked_vs_blind  touchdown error per seed, tracked descent vs blind LAND from 0.8 m (ArduPilot-SITL,
                        results/tracked_descent_main/pairs.csv, n = 30 pairs per method and GPS level)
Copied unchanged (made by analysis/figures_*.py; labels and n are in their titles and READMEs):
  fig_tilt_sweep, fig_naive_vs_cert (results/figures_certified_G1), fig_FD_G1_error, fig_FD_G2_error
  (results/figures_field_design).
"""
from __future__ import annotations

import csv
import math
import shutil
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "analysis"))
sys.path.insert(0, str(REPO / "sim"))
from campaign_figures import C1, C2, INK, INK2, plt  # noqa: E402
from himat_sim import geometry as geo  # noqa: E402

OUT = Path(__file__).resolve().parent
C3 = "#2a9d55"           # third categorical slot (validated order: blue, orange, green)

# field design (sim nominal) values, results/certified_field_design/README.md (bench inputs)
BETA_D, ALPHA_NEAR, ALPHA_FAR = 23.9787, 23.9155, 25.5136
X_D, Z_D, X_F, Z_F = -0.02, -0.17, 0.20, -0.075
S_L, S_G, L_PAR, R_ACQ = 0.169, 0.75, -0.65, 7.0
MOUNT, H_APP = 49.0, 4.0


def cert(h, theta):
    return geo.feasibility_full_tag(h, BETA_D, ALPHA_NEAR + ALPHA_FAR, theta, L_PAR, R_ACQ, S_L, S_G, x_down=X_D,
                                    z_down=Z_D, x_front=X_F, z_front=Z_F, alpha_near_deg=ALPHA_NEAR,
                                    alpha_far_deg=ALPHA_FAR)


def save(fig, name):
    fig.savefig(OUT / f"{name}.pdf", bbox_inches="tight")
    fig.savefig(OUT / f"{name}.png", bbox_inches="tight", dpi=200)
    plt.close(fig)


def fig_geometry():
    """Vehicle at the hand-over instant where the landing tag first fits the down view; x along travel, landing tag at
    0. Shows the down camera's forward edge ray, the front camera's near edge ray, both tags, and m_full."""
    h = H_APP
    r = cert(h, MOUNT)
    m = r["overlap_margin_full_tag_m"]
    near_d = X_D + (h + Z_D) * math.tan(math.radians(BETA_D)) - S_L / 2     # landing centre fully in view, rel. vehicle
    xv = -near_d                                                            # vehicle position: landing tag just fits
    fig, ax = plt.subplots(figsize=(6.8, 3.2))
    ax.grid(False)
    # tags on the ground
    ax.plot([-S_L / 2, S_L / 2], [0, 0], color=C2, lw=5, solid_capstyle="butt")
    gx = -L_PAR
    ax.plot([gx - S_G / 2, gx + S_G / 2], [0, 0], color=C1, lw=5, solid_capstyle="butt")
    ax.text(-0.1, -0.12, "landing tag ID 1 (0.169 m)", ha="right", va="top", fontsize=7, color=INK)
    ax.text(gx + S_G / 2 + 0.05, -0.12, "guidance tag ID 0\n(0.75 m)", ha="left", va="top", fontsize=7, color=INK)
    ax.axhline(0, color=INK2, lw=0.6)
    # vehicle
    ax.plot([xv - 0.25, xv + 0.25], [h, h], color=INK, lw=3, solid_capstyle="round")
    ax.text(xv + 0.3, h, "vehicle", ha="left", va="center", fontsize=7, color=INK)
    # down camera forward edge ray (to the far edge of the landing tag)
    cd = np.array([xv + X_D, h + Z_D])
    ax.plot([cd[0], S_L / 2], [cd[1], 0], color=C2, lw=1.0, ls="--")
    ax.plot([cd[0], cd[0]], [cd[1], 0], color=C2, lw=0.6, ls=":")
    ax.text(cd[0] + 0.05, 1.2, r"$\beta_d$", color=C2, fontsize=9)
    # front camera: optical axis and near edge ray
    cf = np.array([xv + X_F, h + Z_F])
    th, an = math.radians(MOUNT), math.radians(ALPHA_NEAR)
    for ang, ls, lw in ((th, ":", 0.8), (th + an, "--", 1.0)):
        L = (cf[1]) / math.sin(ang)
        ax.plot([cf[0], cf[0] + L * math.cos(ang)], [cf[1], 0], color=C1, lw=lw, ls=ls)
    x_near_f = cf[0] + cf[1] / math.tan(th + an)                            # near edge of the front footprint
    ax.annotate("", xy=(x_near_f, 0.35), xytext=(gx - S_G / 2, 0.35),
                arrowprops=dict(arrowstyle="<->", color=INK, lw=0.8))
    ax.text((x_near_f + gx - S_G / 2) / 2, 0.5, r"$m_\mathrm{full}$ = %.2f m" % m, ha="center", fontsize=8, color=INK)
    ax.text(cf[0] + 0.45, h - 0.1, r"front camera: optical axis (dotted, tilt $\theta$ = %.0f$^\circ$)," % MOUNT
            + "\nnear image edge (dashed)", fontsize=7, color=C1, va="top")
    ax.text(cd[0] - 0.08, h - 0.45, "down camera:\nforward image\nedge (dashed)", fontsize=7, color=C2, ha="right",
            va="top")
    ax.annotate("", xy=(xv - 0.9, h), xytext=(xv - 0.9, 0), arrowprops=dict(arrowstyle="<->", color=INK2, lw=0.7))
    ax.text(xv - 0.95, h / 2, r"$h$ = %.1f m" % h, ha="right", va="center", fontsize=8, color=INK)
    ax.annotate("direction of travel", xy=(xv + 1.0, h + 0.35), xytext=(xv - 0.6, h + 0.35), fontsize=7, color=INK2,
                va="center", arrowprops=dict(arrowstyle="->", color=INK2, lw=0.8))
    ax.set_xlim(xv - 1.4, 3.2)
    ax.set_ylim(-0.6, h + 0.6)
    ax.set_xlabel("along-track position relative to the landing-tag center [m]")
    ax.set_yticks([])
    ax.spines["left"].set_visible(False)
    save(fig, "fig_geometry")
    return {"m_full": m, "x_vehicle": xv}


def fig_margin_vs_tilt():
    tilts = np.arange(38.0, 58.01, 0.1)
    fig, ax = plt.subplots(figsize=(4.6, 2.9))
    for h, col, lab in ((3.0, C3, "h = 3.0 m"), (3.5, C2, "h = 3.5 m"), (4.0, C1, "h = 4.0 m (field design)")):
        m = [cert(h, t)["overlap_margin_full_tag_m"] for t in tilts]
        ax.plot(tilts, m, color=col, lw=2, label=lab)
    ax.axhline(0.20, color=INK2, lw=0.8, ls="--")
    ax.text(38.2, 0.22, "C1 requirement 0.20 m", fontsize=7, color=INK2, va="bottom")
    ax.axhline(0, color=INK2, lw=0.6)
    ax.axvspan(MOUNT - 3, MOUNT + 3, color=C1, alpha=0.08, lw=0)
    ax.axvline(MOUNT, color=INK2, lw=0.8, ls=":")
    ax.text(MOUNT + 0.2, ax.get_ylim()[0] + 0.05, "mount 49.0$^\\circ$\n$\\pm$3$^\\circ$ pitch band", fontsize=7,
            color=INK2, va="bottom")
    ax.set_xlabel(r"effective front tilt $\theta$ [deg]")
    ax.set_ylabel(r"size-aware margin $m_\mathrm{full}$ [m]")
    ax.legend(fontsize=7, loc="upper left")
    save(fig, "fig_margin_vs_tilt")


def fig_tracked_vs_blind():
    rows = list(csv.DictReader(open(REPO / "results/tracked_descent_main/pairs.csv")))
    meth = [("hard_switch", "HiMAT hard switch", C1, "o"), ("perception_aware", "HiMAT perception-aware", C2, "s"),
            ("small_only", "small-only", C3, "^")]
    fig, axs = plt.subplots(1, 2, figsize=(6.8, 3.1), sharex=True, sharey=True)
    for ax, g in zip(axs, ("G1", "G2")):
        for m, lab, col, mk in meth:
            rr = [r for r in rows if r["gps"] == g and r["method"] == m and r["td_err_tracked_m"] and r["td_err_blind_m"]]
            x = np.array([float(r["td_err_blind_m"]) for r in rr])
            y = np.array([float(r["td_err_tracked_m"]) for r in rr])
            ax.scatter(x, y, s=16, color=col, marker=mk, alpha=0.8, linewidths=0.4, edgecolors="white",
                       label=f"{lab} (n = {len(rr)})")
        lim = (0.003, 2.0)
        ax.plot(lim, lim, color=INK2, lw=0.8)
        for v in (0.10, 0.30):
            ax.axhline(v, color=INK2, lw=0.6, ls="--")
            ax.axvline(v, color=INK2, lw=0.6, ls="--")
        ax.set_xscale("log")
        ax.set_yscale("log")
        ax.set_xlim(*lim)
        ax.set_ylim(*lim)
        ax.set_title(f"{g} (ArduPilot-SITL)", fontsize=9, loc="left", color=INK)
        ax.text(0.006, 1.2, "below the diagonal:\ntracked descent better", fontsize=7, color=INK2, va="top")
    axs[0].set_ylabel("touchdown error, tracked descent [m]")
    h_, l_ = axs[1].get_legend_handles_labels()
    fig.supxlabel("touchdown error, blind LAND from 0.8 m [m]", fontsize=9, y=-0.03)
    fig.legend(h_, l_, fontsize=7, loc="lower center", ncol=3, bbox_to_anchor=(0.5, -0.13))
    save(fig, "fig_tracked_vs_blind")


def copy_existing():
    for src in ("results/figures_certified_G1/fig_tilt_sweep", "results/figures_certified_G1/fig_naive_vs_cert",
                "results/figures_field_design/fig_FD_G1_error", "results/figures_field_design/fig_FD_G2_error"):
        for ext in (".pdf", ".png"):
            shutil.copy(REPO / (src + ext), OUT / (Path(src).name + ext))


if __name__ == "__main__":
    g = fig_geometry()
    fig_margin_vs_tilt()
    fig_tracked_vs_blind()
    copy_existing()
    print("m_full at the field design (h 4.0, 49.0 deg):", g["m_full"])
    print("m_full at mount - 3:", cert(H_APP, MOUNT - 3)["overlap_margin_full_tag_m"],
          "naive 37 deg / 3 m (field-design lever arms):", cert(3.0, 37.0)["overlap_margin_full_tag_m"])
