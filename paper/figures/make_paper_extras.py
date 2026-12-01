#!/usr/bin/env python3
"""Extra paper figures (PNG 300 dpi, 6.5 in wide, + PDF) and the Holm adjustment, from committed results or the field logs.

  python paper/figures/make_paper_extras.py --field-runs ~/himat/data/field/2026-11-30

  fig_architecture      system block diagram (from the hardware description in the project notes file / FIELD_PARAMS.md)
  fig_frames            coordinate frames and lever arms, side view (measured mounts, field values)
  fig_gps_fit           GPS model fit: histogram of N/E deviations + autocorrelation from the structure function
                        (results/gps_noise/fit_gps_noise.json; label field, aggregates only)
  fig_sim_results_ci    success rates with Clopper-Pearson 95 % CIs, field design, G1 / G2 (ArduPilot-SITL, n = 30)
                        (results/field_design_G1|G2/summary.csv, results/tracked_descent_main/summary.json)
  fig_field_timeline    one field run (F05): heights, controller state and detections vs time (label field)
  holm_wilcoxon.json    Holm-adjusted p for the 15 paired Wilcoxon tests of results/field_design_G1/paired.csv
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "analysis"))
from campaign_figures import C1, C2, INK, INK2, cp, plt  # noqa: E402
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch, Polygon, Rectangle  # noqa: E402

OUT = Path(__file__).resolve().parent
W_IN = 6.5
C3, C4 = "#2a9d55", "#8a5cc9"


def save(fig, name):
    fig.savefig(OUT / f"{name}.pdf", bbox_inches="tight")
    fig.savefig(OUT / f"{name}.png", bbox_inches="tight", dpi=300)
    plt.close(fig)


# ------------------------------------------------------------------ architecture
def box(ax, x, y, w, h, title, lines=(), fc="#f4f7fb", ec=INK2):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.02,rounding_size=0.08", fc=fc, ec=ec, lw=0.9))
    ax.text(x + w / 2, y + h - 0.16, title, ha="center", va="top", fontsize=8, weight="bold", color=INK)
    for i, ln in enumerate(lines):
        ax.text(x + w / 2, y + h - 0.45 - 0.24 * i, ln, ha="center", va="top", fontsize=6.6, color=INK)


def arrow(ax, a, b, txt=None, off=(0, 0.1), both=False, ls="-"):
    ax.add_patch(FancyArrowPatch(a, b, arrowstyle="<|-|>" if both else "-|>", mutation_scale=9, lw=0.9, color=INK2,
                                 linestyle=ls))
    if txt:
        ax.text((a[0] + b[0]) / 2 + off[0], (a[1] + b[1]) / 2 + off[1], txt, ha="center", va="bottom", fontsize=6.2,
                color=INK2)


def fig_architecture():
    fig, ax = plt.subplots(figsize=(W_IN, 4.4))
    ax.set_xlim(0, 15.6)
    ax.set_ylim(0, 9.6)
    ax.axis("off")
    box(ax, 0.1, 6.3, 3.1, 2.9, "Front camera", ["Arducam B0495 (AR0234)", "960x600, 2x2 binned", "30 fps, USB 3.0",
                                                  "tilt 49 deg down"], fc="#fff4ec")
    box(ax, 0.1, 2.9, 3.1, 2.9, "Down camera", ["Arducam B0445 (IMX296)", "1456x1088, 30 fps", "CSI",
                                                 "straight down"], fc="#fff4ec")
    box(ax, 4.2, 1.3, 5.2, 7.9, "Raspberry Pi 4",
        ["field application (Python, no ROS)", "AprilTag tag36h11 detectors", "decimate 2, 2 threads, 15 Hz cap",
         "tag pose: PnP, calibrated K and D", "lever arms, pose at image time",
         "constant-velocity tag tracks", "state machine and hand-over", "guidance and tracked descent",
         "ground reference z_ground", "override latch", "logs: obs, state, events",
         "pymavlink: velocity setpoints, LAND"], fc="#eef5fd")
    box(ax, 10.4, 4.3, 5.1, 4.9, "Pixhawk 6X", ["ArduCopter 4.6.3", "EKF3: GPS (u-blox M10), baro,", "IMU, compass",
                                                "GUIDED velocity control", "LAND, failsafes, dataflash log",
                                                "streams at 25 Hz: local position,", "attitude, global position"],
        fc="#eefbf2")
    box(ax, 10.4, 0.2, 2.45, 3.1, "RC receiver", ["FlySky FS-iA6B", "iBUS", "SwC: Loiter /", "Guided / Land"])
    box(ax, 13.05, 0.2, 2.45, 3.1, "Telemetry", ["433 MHz radio", "to the GCS", "(Mission", "Planner)"])
    arrow(ax, (3.2, 7.6), (4.2, 7.6), "images")
    arrow(ax, (3.2, 4.3), (4.2, 4.3), "images")
    arrow(ax, (9.4, 7.4), (10.4, 7.4), "setpoints", (0, 0.08))
    arrow(ax, (10.4, 5.9), (9.4, 5.9), "pose", (0, 0.08))
    ax.text(9.9, 5.4, "MAVLink\nTELEM2\n115200", ha="center", va="top", fontsize=6, color=INK2)
    arrow(ax, (11.6, 3.3), (11.6, 4.3))
    arrow(ax, (14.3, 3.3), (14.3, 4.3), both=True)
    ax.text(0.15, 1.4, "Flight battery 4S 3300 mAh.\nSimulation: same controller core\nvia ROS 2 and MAVROS,\n"
            "ArduPilot SITL and Gazebo.", fontsize=6.2, color=INK2, va="center")
    save(fig, "fig_architecture")


# ------------------------------------------------------------------ frames
def axes2d(ax, o, ex, ez, lx, lz, col, s=0.45):
    for d, lab in ((ex, lx), (ez, lz)):
        ax.add_patch(FancyArrowPatch(o, (o[0] + s * d[0], o[1] + s * d[1]), arrowstyle="-|>", mutation_scale=8,
                                     lw=1.1, color=col))
        ax.text(o[0] + 1.18 * s * d[0], o[1] + 1.18 * s * d[1], lab, color=col, fontsize=7, ha="center", va="center")


def fig_frames():
    cams = json.loads(json.dumps(__import__("yaml").safe_load(open(REPO / "field/pad/field_design/cameras.yaml"))))
    lay = __import__("yaml").safe_load(open(REPO / "field/pad/field_design/layout.yaml"))
    mf = cams["front"]["T_body_optical"]["xyz_m"]
    md = cams["down"]["T_body_optical"]["xyz_m"]
    tilt = float(cams["front"]["tilt_deg"])
    fig, ax = plt.subplots(figsize=(W_IN, 3.0))
    h, x0 = 2.2, 0.0
    ax.plot([-1.2, 6.6], [0, 0], color=INK2, lw=0.8)
    sL, sG, gap = float(lay["landing"]["black_edge_m"]), float(lay["guidance"]["black_edge_m"]), 0.65
    xl = 3.0
    ax.add_patch(Rectangle((xl - sL / 2, -0.04), sL, 0.04, color=C2))
    ax.add_patch(Rectangle((xl + gap - sG / 2, -0.04), sG, 0.04, color=C1))
    ax.text(xl - 0.15, -0.22, "landing tag ID 1", ha="right", fontsize=6.5, color=C2)
    ax.text(xl + gap + sG / 2 + 0.1, -0.22, "guidance tag ID 0", ha="left", fontsize=6.5, color=C1)
    axes2d(ax, (xl + gap, 0.0), (1, 0), (0, 1), "", "$z_t$", C1, 0.4)
    ax.text(xl + gap + 0.5, 0.1, "$y_t$", color=C1, fontsize=7)
    axes2d(ax, (-1.0, 0.0), (1, 0), (0, 1), "E/N", "U", INK2, 0.5)
    ax.text(-1.0, -0.22, "local ENU (EKF origin)", fontsize=6.5, color=INK2, ha="left")
    # vehicle body
    ax.add_patch(Rectangle((x0 - 0.3, h - 0.06), 0.6, 0.12, color="#cfd6de"))
    axes2d(ax, (x0, h), (1, 0), (0, 1), "$x_b$ (F)", "$z_b$ (U)", INK, 0.5)
    pf = (x0 + mf[0], h + mf[2])
    pd = (x0 + md[0], h + md[2])
    ax.plot(*pf, "o", color=C1, ms=4)
    ax.plot(*pd, "o", color=C2, ms=4)
    th = math.radians(tilt)
    ax.plot([pf[0], pf[0] + 2.9 * math.cos(th)], [pf[1], pf[1] - 2.9 * math.sin(th)], color=C1, lw=0.8, ls="--")
    ax.text(pf[0] + 0.75, pf[1] - 0.45, f"front optical axis\n{tilt:.0f} deg below horizon", fontsize=6.3, color=C1)
    ax.plot([pd[0], pd[0]], [pd[1], 0.05], color=C2, lw=0.8, ls="--")
    ax.text(pd[0] - 0.08, 0.9, "down optical axis", fontsize=6.3, color=C2, rotation=90, ha="right")
    ax.text(1.3, 2.75, f"lever arms (FLU): front ({mf[0]:+.2f}, {mf[1]:+.2f}, {mf[2]:+.3f}) m, "
            f"down ({md[0]:+.2f}, {md[1]:+.2f}, {md[2]:+.2f}) m", fontsize=6, color=INK2, ha="left", va="center")
    ax.annotate("", xy=(x0 - 0.45, 0), xytext=(x0 - 0.45, h), arrowprops=dict(arrowstyle="<->", lw=0.7, color=INK2))
    ax.text(x0 - 0.52, h / 2, "$h$", fontsize=8, ha="right", color=INK)
    ax.text(4.6, 1.6, "approach direction $\\rightarrow$", fontsize=7, color=INK2)
    ax.set_xlim(-1.3, 6.7)
    ax.set_ylim(-0.4, 2.9)
    ax.set_aspect("equal")
    ax.axis("off")
    save(fig, "fig_frames")


# ------------------------------------------------------------------ GPS fit
def fig_gps_fit():
    d = json.loads((REPO / "results/gps_noise/fit_gps_noise.json").read_text())
    w = d["windows"]
    edges = np.array(w[0]["hist_edges_m"])
    cn = sum(np.array(x["hist_n_counts"]) for x in w)
    ce = sum(np.array(x["hist_e_counts"]) for x in w)
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(W_IN, 2.6))
    c = 0.5 * (edges[1:] + edges[:-1])
    bw = edges[1] - edges[0]
    n = cn.sum()
    a1.bar(c - bw * 0.2, cn / (n * bw), width=bw * 0.4, color=C1, label="north")
    a1.bar(c + bw * 0.2, ce / (ce.sum() * bw), width=bw * 0.4, color=C2, label="east")
    xs = np.linspace(-2, 2, 200)
    s = 0.45
    a1.plot(xs, np.exp(-xs ** 2 / (2 * s * s)) / (s * math.sqrt(2 * math.pi)), color=INK, lw=1.1,
            label="G1 model, $\\sigma$ = 0.45 m")
    a1.set_xlabel("deviation from window mean [m]")
    a1.set_ylabel("density [1/m]")
    a1.legend(fontsize=6.5, frameon=False)
    a1.set_title(f"(a) position deviations (field, n = {n} samples, 2 logs)", fontsize=7.5, loc="left")
    for x, col, mk in ((w[0], C1, "o"), (w[1], C2, "s")):
        for axn, ls in (("n", "-"), ("e", "--")):
            f = x[f"gm_fit_{axn}"]
            sf = f["structure_fn"]
            lag = np.array([r["lag_s"] for r in sf])
            D = np.array([r["D_m2"] for r in sf])
            rho = 1 - D / (2 * f["sigma_m"] ** 2)
            a2.plot(lag, rho, mk, ms=2.2, color=col, alpha=0.7, ls="none")
    lag = np.linspace(0, 600, 300)
    a2.plot(lag, np.exp(-lag / 60.0), color=INK, lw=1.2, label="G1 model, $\\tau$ = 60 s")
    a2.plot([], [], "o", color=C1, ms=3, label="log 1 (N, E)")
    a2.plot([], [], "s", color=C2, ms=3, label="log 2 (N, E)")
    a2.set_xlabel("lag $\\Delta t$ [s]")
    a2.set_ylabel("autocorrelation $1 - D(\\Delta t)/2\\hat\\sigma^2$")
    a2.set_ylim(-1.2, 1.1)
    a2.legend(fontsize=6.5, frameon=False, loc="lower left")
    a2.set_title("(b) autocorrelation from the structure function", fontsize=7.5, loc="left")
    fig.tight_layout()
    save(fig, "fig_gps_fit")


# ------------------------------------------------------------------ simulation CIs
def fig_sim_results_ci():
    names = {"hard_switch": "hard switch", "perception_aware": "perception-aware", "small_only": "small-only",
             "large_only": "large-only", "plnd_a": "PLND-A (3 m)", "plnd_a_high": "PLND-A-high (6 m)"}
    fig, axes = plt.subplots(1, 2, figsize=(W_IN, 3.0), sharey=True)
    td = json.loads((REPO / "results/tracked_descent_main/summary.json").read_text())["levels"]
    for ax, lvl in zip(axes, ("G1", "G2")):
        rows = {r["group"].split("/")[0]: r for r in csv.DictReader(open(REPO / f"results/field_design_{lvl}/summary.csv"))}
        items = []
        for m in ("hard_switch", "perception_aware", "small_only"):
            t = td[lvl][m]
            items.append((names[m] + ", tracked", t["succ10"]["tracked"][0], t["succ30"]["tracked"][0], 30, C3))
        for m in names:
            r = rows[m]
            items.append((names[m] + ("" if m.startswith("plnd") else ", blind 0.8 m"), int(r["succ10_k"]),
                          int(r["succ30_k"]), int(r["n"]), C1 if not m.startswith("plnd") else C2))
        for i, (lab, k10, k30, n, col) in enumerate(items):
            y = len(items) - 1 - i
            for k, mk, dy in ((k10, "o", 0.15), (k30, "s", -0.15)):
                lo, hi = cp(k, n)
                ax.plot([lo, hi], [y + dy, y + dy], color=col, lw=1.0)
                ax.plot([k / n], [y + dy], mk, color=col, ms=4, mfc=col if mk == "o" else "white")
        ax.set_yticks(range(len(items)))
        ax.set_yticklabels([it[0] for it in items][::-1], fontsize=6.5)
        ax.set_xlim(-0.02, 1.02)
        ax.set_xlabel("success rate (95% CI)")
        ax.set_title(f"{lvl} (ArduPilot-SITL, n = 30 per method)", fontsize=7.5, loc="left")
        ax.grid(axis="x", color="#e6e6e6", lw=0.6)
    axes[0].plot([], [], "o", color=INK2, ms=4, label="within 0.10 m")
    axes[0].plot([], [], "s", color=INK2, ms=4, mfc="white", label="within 0.30 m")
    axes[0].legend(fontsize=6.5, frameon=False, loc="lower left")
    fig.tight_layout()
    save(fig, "fig_sim_results_ci")


# ------------------------------------------------------------------ field timeline
def fig_field_timeline(run_dir: Path):
    obs = list(csv.DictReader(open(run_dir / "obs.csv")))
    st = list(csv.DictReader(open(run_dir / "state.csv")))
    ev = [json.loads(x) for x in open(run_dir / "events.jsonl")]
    core = next(e for e in ev if e.get("event") == "phase" and e.get("phase") == "CORE")
    t0, zg = core["t"], core["z_ground"]
    ts = np.array([float(r["t"]) for r in st]) - t0
    z = np.array([float(r["z"]) for r in st]) - zg
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(W_IN, 3.6), sharex=True, gridspec_kw={"height_ratios": [3, 1.3]})
    a1.plot(ts, z, color=INK2, lw=1.0, label="EKF height above the ground reference")
    for cam, tid, col, lab in (("front", "0", C1, "tag-derived, front camera, ID 0"),
                               ("down", "1", C2, "tag-derived, down camera, ID 1")):
        o = [(float(r["t"]) - t0, -json.loads(r["p_rel"])[2] + 0.22) for r in obs if r["camera"] == cam
             and r["tag_id"] == tid and float(r["t"]) >= t0 - 3]
        if o:
            a1.plot([x[0] for x in o], [x[1] for x in o], ".", ms=2, color=col, label=lab + " (+0.22 m rest height)")
    a1.set_ylabel("height [m]")
    a1.legend(fontsize=6, frameon=False, loc="upper right")
    a1.set_title(f"Field run {run_dir.name.split('_')[1]} (field, single run): height, state and detections vs time",
                 fontsize=7.5, loc="left")
    tr = [(e["t"] - t0, e["to"]) for e in ev if e.get("event") == "transition"]
    tend = ts[-1]
    short = {"SEARCH_GUIDANCE": "S", "APPROACH": "AP", "HANDOFF": "H", "ALIGN": "AL", "DESCEND": "D",
             "TRACKED_DESCENT": "TD", "LAND": "LAND", "DONE": ""}
    cols = [C1, "#bcd6f5", "#9ab3d0", C3, "#a9dcbc", C4, "#d9c9ef", "#ffffff"]
    for i, (ta, s) in enumerate(tr):
        tb = tr[i + 1][0] if i + 1 < len(tr) else tend
        if tb > ta:
            a2.add_patch(Rectangle((ta, 1.2), tb - ta, 0.6, color=cols[i % len(cols)], alpha=0.8))
            if tb - ta > 0.6:
                a2.text((ta + tb) / 2, 1.5, short.get(s, s), ha="center", va="center", fontsize=6)
    for cam, tid, y, col in (("front", "0", 0.75, C1), ("down", "1", 0.3, C2)):
        tt = [float(r["t"]) - t0 for r in obs if r["camera"] == cam and r["tag_id"] == tid and float(r["t"]) >= t0 - 3]
        a2.vlines(tt, y - 0.15, y + 0.15, color=col, lw=0.4)
    a2.set_yticks([0.3, 0.75, 1.5])
    a2.set_yticklabels(["down ID 1", "front ID 0", "state"], fontsize=6.5)
    a2.set_ylim(0, 2)
    a2.set_xlabel("time since the pilot hand-over to the application [s]")
    a2.set_xlim(-3, tend)
    fig.tight_layout()
    save(fig, "fig_field_timeline")


# ------------------------------------------------------------------ field touchdown, manual vs log-based
def fig_field_touchdown_2panel():
    F = REPO / "results/field_2026-11-30"
    runs = [r for r in csv.DictReader(open(F / "field_runs.csv")) if r["run_kind"] == "command"]
    est = {r["run"]: r for r in csv.DictReader(open(F / "touchdown_estimate/touchdown_estimate.csv")) if r.get("est_err_m")}
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(W_IN, 3.3))
    num = lambda v: float(v) if v not in (None, "") else None
    for ax in (a1, a2):
        th = np.linspace(0, 2 * math.pi, 200)
        for rad in (10, 30):
            ax.plot(rad * np.cos(th), rad * np.sin(th), color=INK2, lw=0.7, ls="--")
            ax.text(rad * 0.71, rad * 0.71, f"{rad / 100:.2f} m", fontsize=6, color=INK2)
        ax.plot([0], [0], "+", color=INK, ms=8)
        ax.set_aspect("equal")
        ax.set_xlabel("right of travel [cm]")
    n_dir = n_mag = 0
    for r in runs:
        fwd, rgt = num(r["touchdown_fwd_m"]), num(r["touchdown_right_m"])
        fs = r["pilot_override"] == "True"
        if fwd is not None and rgt is not None:
            n_dir += 1
            a1.plot(100 * rgt, 100 * fwd, "s" if fs else "o", color=C2 if fs else C1, ms=5, mec="white", mew=0.5)
        else:
            n_mag += 1
    a1.plot([], [], "o", color=C1, label="flown to touchdown by the app")
    a1.plot([], [], "s", color=C2, label="battery-failsafe LAND")
    a1.set_title(f"(a) manual, with direction (n = {n_dir};\n{n_mag} runs magnitude only, not shown)", fontsize=7,
                 loc="left")
    a1.set_ylabel("beyond the tag along travel [cm]")
    a1.legend(fontsize=6, frameon=False, loc="lower left")
    for r in runs:
        e = est.get(r["run"])
        if not e:
            continue
        x, y, sg = 100 * float(e["est_right_m"]), 100 * float(e["est_fwd_m"]), 100 * float(e["sigma_est_m"])
        fs = r["pilot_override"] == "True"
        col = C2 if fs else C1
        a2.add_patch(plt.Circle((x, y), sg, fill=False, color=col, lw=0.5, alpha=0.5))
        a2.plot(x, y, "s" if fs else "o", color=col, ms=4, mec="white", mew=0.5)
    a2.set_title(f"(b) log-based estimate, circles $1\\sigma$ (n = {len(est)})", fontsize=7, loc="left")
    for ax in (a1, a2):
        ax.set_xlim(-45, 45)
        ax.set_ylim(-45, 45)
    fig.tight_layout()
    save(fig, "fig_field_touchdown_2panel")


# ------------------------------------------------------------------ field-design error figures, stacked
def fig_fd_errors():
    """Fig. 9/10 of the earlier draft merged: (a) G2 above (b) G1, rasterized at 300 dpi from the committed PDFs."""
    import subprocess
    import tempfile
    from PIL import Image
    ims = []
    with tempfile.TemporaryDirectory() as d:
        for lvl in ("G2", "G1"):
            subprocess.run(["pdftoppm", "-png", "-r", "300", "-singlefile", str(OUT / f"fig_FD_{lvl}_error.pdf"),
                            f"{d}/{lvl}"], check=True)
            ims.append(Image.open(f"{d}/{lvl}.png").convert("RGB"))
    w = max(i.width for i in ims)
    fig, axes = plt.subplots(2, 1, figsize=(W_IN, W_IN * sum(i.height for i in ims) / w))
    for ax, im, lab in zip(axes, ims, ("(a) G2", "(b) G1")):
        ax.imshow(im)
        ax.set_axis_off()
        ax.text(0.0, 1.0, lab, transform=ax.transAxes, va="top", ha="left", fontsize=8, weight="bold", color=INK)
    fig.subplots_adjust(hspace=0.02, left=0, right=1, top=1, bottom=0)
    fig.savefig(OUT / "fig_FD_errors.png", dpi=300, bbox_inches="tight", pad_inches=0.02)
    fig.savefig(OUT / "fig_FD_errors.pdf", dpi=300, bbox_inches="tight", pad_inches=0.02)
    plt.close(fig)


# ------------------------------------------------------------------ Holm
def holm():
    rows = list(csv.DictReader(open(REPO / "results/field_design_G1/paired.csv")))
    p = np.array([float(r["wilcoxon_p"]) for r in rows])
    m = len(p)
    order = np.argsort(p)
    adj = np.empty(m)
    run = 0.0
    for rank, i in enumerate(order):
        run = max(run, min(1.0, (m - rank) * p[i]))
        adj[i] = run
    out = {"label": "ArduPilot-SITL", "source": "results/field_design_G1/paired.csv (wilcoxon_p, 4 decimals)",
           "method": "Holm step-down, family = all 15 paired Wilcoxon tests, alpha 0.05",
           "tests": [{"a": r["a"], "b": r["b"], "p": float(r["wilcoxon_p"]), "p_holm": round(float(a), 4),
                      "reject_0.05": bool(a < 0.05)} for r, a in zip(rows, adj)]}
    (REPO / "results/field_design_G1/holm_wilcoxon.json").write_text(json.dumps(out, indent=1))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--field-runs", default=str(Path("~/himat/data/field/2026-11-30").expanduser()))
    ap.add_argument("--timeline-run", default="2026-11-30_F05_cmd")
    a = ap.parse_args()
    fig_architecture()
    fig_frames()
    fig_gps_fit()
    fig_sim_results_ci()
    fig_field_timeline(Path(a.field_runs).expanduser() / a.timeline_run)
    fig_field_touchdown_2panel()
    fig_fd_errors()
    h = holm()
    for t in h["tests"]:
        if t["a"] in ("hard_switch",) and t["b"] == "perception_aware":
            print("Holm hard_switch vs perception_aware:", t)


if __name__ == "__main__":
    main()
