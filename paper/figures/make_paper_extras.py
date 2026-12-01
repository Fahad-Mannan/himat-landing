#!/usr/bin/env python3
"""Paper figures in the shared paper style (paper_style.py), drawn at their printed width, and the Holm adjustment.

  python paper/figures/make_paper_extras.py --field-runs ~/himat/data/field/2026-11-30 [--out paper/figures/corrected]

  fig_architecture            Fig. 1: system architecture of the field configuration (6.5 in wide)
  fig_frames                  Fig. 3: frames and lever arms, side view (field mounts; field/pad/field_design)
  fig_gps_fit                 Fig. 6: GPS model fit (results/gps_noise/fit_gps_noise.json; field, aggregates only)
  fig_field_timeline          Fig. 14: field run F05 (field, single run; companion-computer run log)
  fig_field_touchdown_2panel  Fig. 15: touchdown position, manual vs log-based (results/field_2026-11-30)
  holm_wilcoxon.json          Holm-adjusted p for the 15 paired Wilcoxon tests of results/field_design_G1/paired.csv
Fig. 9 (field-design errors) is drawn natively by make_paper_figures.py.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np
import yaml

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
import paper_style as ps  # noqa: E402
from paper_style import C1, C2, C3, C4, INK, INK2, plt  # noqa: E402
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch, Rectangle  # noqa: E402

ps.apply()
OUT = ps.OUT


# ------------------------------------------------------------------ Fig. 1 architecture
class Canvas:
    """Axes in inches (x right, y up) covering the whole figure, with text measurement."""

    def __init__(self, w, h):
        self.fig = plt.figure(figsize=(w, h), layout="none")
        self.ax = self.fig.add_axes([0, 0, 1, 1])
        self.ax.set_xlim(0, w)
        self.ax.set_ylim(0, h)
        self.ax.axis("off")
        self.fig.canvas.draw()
        self.r = self.fig.canvas.get_renderer()

    def size(self, s, fs, weight="normal"):
        t = self.ax.text(0, 0, s, fontsize=fs, weight=weight)
        bb = t.get_window_extent(self.r)
        t.remove()
        return bb.width / self.fig.dpi, bb.height / self.fig.dpi


FS_T, FS_B, PAD = 9, 7.5, 0.07
LH = FS_B * 1.22 / 72                       # body line height [in]
GROUP_FC = {"sensor": "#fff4ec", "pi": "#eef5fd", "pixhawk": "#eefbf2", "link": "#f4f4f4"}


def _box(cv, x, y, w, h, fc, lw=0.9, rs=0.06):
    cv.ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle=f"round,pad=0,rounding_size={rs}", fc=fc, ec=INK2, lw=lw))


def _lines(cv, x, ytop, lines, fs=FS_B, bold_first=0, ha="left"):
    for i, ln in enumerate(lines):
        cv.ax.text(x, ytop - i * LH, ln, fontsize=fs, ha=ha, va="top", color=INK,
                   weight="bold" if i < bold_first else "normal")


def _arrow(cv, a, b, both=False):
    cv.ax.add_patch(FancyArrowPatch(a, b, arrowstyle="<|-|>" if both else "-|>", mutation_scale=8, lw=0.9,
                                    color=INK2, shrinkA=0, shrinkB=0))


def fig_architecture():
    W, H = 6.5, 3.6
    cv = Canvas(W, H)
    sens = [("Front camera", ["Arducam B0495", "(AR0234)", "960x600,", "2x2 binned, 30 fps", "USB 3.0",
                              "tilted 49 deg down"]),
            ("Down camera", ["Arducam B0445", "(IMX296)", "1456x1088, 30 fps", "CSI", "straight down"])]
    pipe = [["1 Image capture", "(picamera2, USB)"],
            ["2 AprilTag detection", "(tag36h11; decimate 2,", "2 threads; ≤15 Hz per camera)"],
            ["3 Tag pose", "(PnP, calibrated K, D;", "lever arms; pose at image time)"],
            ["4 Tag tracks", "(constant-velocity)"],
            ["5 State machine: hand-over,", "guidance, tracked descent", "(ground reference z_ground,",
             "override latch)"],
            ["6 MAVLink interface", "(pymavlink) and logs"]]
    bold = [1, 1, 1, 1, 2, 1]
    pix = ["ArduCopter 4.6.3", "EKF3 with GPS u-blox M10,", "barometer, IMU, compass", "GUIDED velocity control",
           "LAND and failsafes", "dataflash log"]
    rc = ["FlySky FS-iA6B,", "iBUS", "SwC: Loiter /", "Guided / Land"]
    tel = ["433 MHz radio,", "Mission Planner", "GCS"]
    wtxt = lambda L: max(cv.size(s, FS_B)[0] for s in L)
    wA = max(wtxt(l) for _, l in sens) + 2 * PAD
    wB_in = max(max(cv.size(s, FS_B, "bold" if i < b else "normal")[0] for i, s in enumerate(p))
                for p, b in zip(pipe, bold)) + 2 * PAD
    wB = wB_in + 2 * PAD
    wC = max(wtxt(pix), cv.size("Pixhawk 6X", FS_T, "bold")[0]) + 2 * PAD
    links1 = ["images", "(USB 3.0)"], ["images", "(CSI)"]
    links2 = [["velocity", "setpoints, LAND"], ["pose, attitude,", "height (streams", "at 25 Hz)"],
              ["MAVLink over", "TELEM2,", "115200 baud"]]
    g1 = max(wtxt(l) for l in links1) + 0.16
    g2 = max(wtxt(l) for l in links2) + 0.16
    x0 = 0.03
    xA, xB = x0, x0 + wA + g1
    xC = xB + wB + g2
    assert xC + wC <= W - 0.02, ("too wide", xC + wC)
    wC = W - 0.03 - xC
    th = FS_T * 1.3 / 72
    top, bot = H - 0.04, 0.04
    # Raspberry Pi with stacked sub-boxes
    _box(cv, xB, bot, wB, top - bot, GROUP_FC["pi"])
    cv.ax.text(xB + wB / 2, top - PAD, "Raspberry Pi 4", fontsize=FS_T, weight="bold", ha="center", va="top", color=INK)
    hs = [len(p) * LH + 2 * PAD - 0.02 for p in pipe]
    avail = (top - PAD - th - 0.05) - (bot + PAD)
    gap = (avail - sum(hs)) / (len(pipe) - 1)
    assert gap >= 0.03, ("Pi box too short", gap)
    y = top - PAD - th - 0.05
    sub_y = []
    for p, b, hh in zip(pipe, bold, hs):
        _box(cv, xB + PAD, y - hh, wB - 2 * PAD, hh, "#ffffff", lw=0.7, rs=0.04)
        _lines(cv, xB + 2 * PAD, y - PAD + 0.01, p, bold_first=b)
        sub_y.append((y - hh, y))
        y -= hh + gap
    # sensors
    hA = [th + len(l) * LH + 2 * PAD + 0.03 for _, l in sens]
    ya = [top - hA[0], top - hA[0] - 0.22 - hA[1]]
    for (title, lines), yy, hh in zip(sens, ya, hA):
        _box(cv, xA, yy, wA, hh, GROUP_FC["sensor"])
        cv.ax.text(xA + wA / 2, yy + hh - PAD, title, fontsize=FS_T, weight="bold", ha="center", va="top", color=INK)
        _lines(cv, xA + PAD, yy + hh - PAD - th - 0.02, lines)
    cv.ax.text(xA, ya[1] - 0.14, "Flight battery: 4S, 3300 mAh", fontsize=FS_B, va="top", color=INK)
    for (yy, hh), lab in zip(zip(ya, hA), links1):
        ym = yy + hh / 2
        _arrow(cv, (xA + wA, ym), (xB, ym))
        _lines(cv, xA + wA + g1 / 2, ym + 2 * LH + 0.03, lab, ha="center")
    # Pixhawk and bottom row
    hC = th + len(pix) * LH + 2 * PAD + 0.03
    yC = top - hC
    _box(cv, xC, yC, wC, hC, GROUP_FC["pixhawk"])
    cv.ax.text(xC + wC / 2, top - PAD, "Pixhawk 6X", fontsize=FS_T, weight="bold", ha="center", va="top", color=INK)
    _lines(cv, xC + PAD, top - PAD - th - 0.02, pix)
    xr0 = xB + wB + 0.12                              # bottom row: under the Pixhawk, extending under the link gap
    wb = (W - 0.03 - xr0 - 0.08) / 2
    assert wb >= max(wtxt(rc), wtxt(tel)) + 2 * PAD, ("bottom boxes too narrow", wb)
    hb = th + max(len(rc), len(tel)) * LH + 2 * PAD + 0.03
    for i, (title, lines) in enumerate((("RC receiver", rc), ("Telemetry", tel))):
        xb = xr0 + i * (wb + 0.08)
        _box(cv, xb, bot, wb, hb, GROUP_FC["link"])
        cv.ax.text(xb + wb / 2, bot + hb - PAD, title, fontsize=FS_T, weight="bold", ha="center", va="top", color=INK)
        _lines(cv, xb + PAD, bot + hb - PAD - th - 0.02, lines)
        xa = max(xb + 0.22, xC + 0.15)
        _arrow(cv, (xa, bot + hb), (xa, yC), both=(i == 1))
        cv.ax.text(xa + (-0.07 if i == 0 else 0.07), (bot + hb + yC) / 2, "pilot commands" if i == 0 else "telemetry",
                   fontsize=FS_B, va="center", ha="right" if i == 0 else "left", color=INK)
    # Pi <-> Pixhawk links
    ym1, ym2 = yC + hC * 0.70, yC + hC * 0.30
    _arrow(cv, (xB + wB, ym1), (xC, ym1))
    _arrow(cv, (xC, ym2), (xB + wB, ym2))
    xm = xB + wB + g2 / 2
    _lines(cv, xm, ym1 + 2 * LH + 0.02, links2[0], ha="center")
    _lines(cv, xm, ym2 + 3 * LH + 0.02, links2[1], ha="center")
    _lines(cv, xm, ym2 - 0.08, links2[2], ha="center")
    rep = ps.save(cv.fig, "fig_architecture", OUT)
    rep["layout_in"] = {"sensors_w": round(wA, 2), "pi_w": round(wB, 2), "pixhawk_w": round(wC, 2),
                        "gap1": round(g1, 2), "gap2": round(g2, 2), "pi_subbox_gap": round(gap, 3)}
    return rep


# ------------------------------------------------------------------ Fig. 3 frames
def _axis(ax, o, d, s, col, lw=1.1):
    tip = (o[0] + s * d[0], o[1] + s * d[1])
    ax.add_patch(FancyArrowPatch(o, tip, arrowstyle="-|>", mutation_scale=8, lw=lw, color=col, shrinkA=0, shrinkB=0))
    return tip


def fig_frames():
    cams = yaml.safe_load(open(REPO / "field/pad/field_design/cameras.yaml"))
    lay = yaml.safe_load(open(REPO / "field/pad/field_design/layout.yaml"))
    mf = cams["front"]["T_body_optical"]["xyz_m"]
    md = cams["down"]["T_body_optical"]["xyz_m"]
    tilt = float(cams["front"]["tilt_deg"])
    fig, ax = ps.figure(0.8, 2.05)
    ax.grid(False)
    h, x0 = 2.2, 0.0
    xE = -4.35                                         # ENU axis pair, its label clear of the h arrow
    ax.plot([xE - 0.15, 6.6], [0, 0], color=INK2, lw=0.8)
    sL, sG, gap = float(lay["landing"]["black_edge_m"]), float(lay["guidance"]["black_edge_m"]), 0.65
    xl = 3.0
    ax.add_patch(Rectangle((xl - sL / 2, -0.04), sL, 0.04, color=C2))
    ax.add_patch(Rectangle((xl + gap - sG / 2, -0.04), sG, 0.04, color=C1))
    ax.text(xl - 0.15, -0.12, "landing tag ID 1", ha="right", va="top", color=INK)
    ax.text(xl + gap + sG / 2 + 0.1, -0.12, "guidance tag ID 0", ha="left", va="top", color=INK)
    tz = _axis(ax, (xl + gap, 0.0), (0, 1), 0.4, C1)
    ty = _axis(ax, (xl + gap, 0.0), (1, 0), 0.4, C1)
    ax.text(tz[0], tz[1] + 0.06, "$z_t$", ha="center", va="bottom", color=INK)
    ax.text(ty[0] + 0.06, 0.04, "$y_t$", ha="left", va="bottom", color=INK)
    tE = _axis(ax, (xE, 0.0), (1, 0), 0.5, INK2)
    tU = _axis(ax, (xE, 0.0), (0, 1), 0.5, INK2)
    ax.text(tE[0] + 0.08, 0.05, "E/N (along approach)", ha="left", va="bottom", color=INK)
    ax.text(tU[0], tU[1] + 0.06, "U", ha="center", va="bottom", color=INK)
    ax.text(xE, -0.12, "local ENU (EKF origin)", ha="left", va="top", color=INK)
    ax.add_patch(Rectangle((x0 - 0.3, h - 0.06), 0.6, 0.12, color="#cfd6de"))
    tx = _axis(ax, (x0, h), (1, 0), 0.5, INK)
    tzb = _axis(ax, (x0, h), (0, 1), 0.5, INK)
    ax.text(tx[0] + 0.08, h, "$x_b$ (F)", ha="left", va="center", color=INK)
    ax.text(tzb[0], tzb[1] + 0.06, "$z_b$ (U)", ha="center", va="bottom", color=INK)
    pf = (x0 + mf[0], h + mf[2])
    pd = (x0 + md[0], h + md[2])
    ax.plot(*pf, "o", color=C1, ms=4)
    ax.plot(*pd, "o", color=C2, ms=4)
    th = math.radians(tilt)
    ax.plot([pf[0], pf[0] + 2.9 * math.cos(th)], [pf[1], pf[1] - 2.9 * math.sin(th)], color=C1, lw=0.8, ls="--")
    ax.text(1.3, 1.95, f"front optical axis\n{tilt:.0f} deg below horizon", color=INK, va="top")
    ax.plot([pd[0], pd[0]], [pd[1], 0.05], color=C2, lw=0.8, ls="--")
    ax.text(pd[0] - 0.08, 1.0, "down optical\naxis", color=INK, rotation=90, ha="right", va="center")
    ax.text(1.05, 3.2, f"lever arms (FLU): front ({mf[0]:+.2f}, {mf[1]:+.2f}, {mf[2]:+.3f}) m,\n"
            f"down ({md[0]:+.2f}, {md[1]:+.2f}, {md[2]:+.2f}) m", color=INK, ha="left", va="top")
    xh = x0 - 0.75
    ax.annotate("", xy=(xh, 0), xytext=(xh, h), arrowprops=dict(arrowstyle="<->", lw=0.7, color=INK2, shrinkA=0,
                                                                 shrinkB=0))
    ax.text(xh - 0.08, h / 2, "$h$", fontsize=8, ha="right", va="center", color=INK)
    ax.text(4.6, 1.6, "approach direction $\\rightarrow$", color=INK)
    ax.set_xlim(xE - 0.2, 6.7)
    ax.set_ylim(-0.48, 3.25)
    ax.set_aspect("equal")
    ax.axis("off")
    return ps.save(fig, "fig_frames", OUT)


# ------------------------------------------------------------------ Fig. 6 GPS fit
TITLE_PAD = 22                  # Fig. 6: room for (b)'s legend between its axes and its title


def fig_gps_fit():
    d = json.loads((REPO / "results/gps_noise/fit_gps_noise.json").read_text())
    w = d["windows"]
    edges = np.array(w[0]["hist_edges_m"])
    cn = sum(np.array(x["hist_n_counts"]) for x in w)
    ce = sum(np.array(x["hist_e_counts"]) for x in w)
    fig, (a1, a2) = ps.figure(1.0, 2.9, ncols=2)
    c = 0.5 * (edges[1:] + edges[:-1])
    bw = edges[1] - edges[0]
    n = cn.sum()
    a1.bar(c - bw * 0.2, cn / (n * bw), width=bw * 0.4, color=C1, label="north")
    a1.bar(c + bw * 0.2, ce / (ce.sum() * bw), width=bw * 0.4, color=C2, label="east")
    xs = np.linspace(-2, 2, 200)
    s = 0.45
    a1.plot(xs, np.exp(-xs ** 2 / (2 * s * s)) / (s * math.sqrt(2 * math.pi)), color=INK, lw=1.1,
            label="G1 model, $\\sigma$ = 0.45 m")
    a1.set_xlabel("Deviation from window mean [m]")
    a1.set_ylabel("Density [1/m]")
    a1.set_ylim(0, a1.get_ylim()[1] * 1.45)
    a1.legend(loc="upper left", handlelength=1.2)
    a1.set_title("(a) Position deviations", loc="left", pad=TITLE_PAD)        # same pad as (b): same baseline
    for x, col, mk in ((w[0], C1, "o"), (w[1], C2, "s")):
        for axn in ("n", "e"):
            f = x[f"gm_fit_{axn}"]
            sf = f["structure_fn"]
            lag = np.array([r["lag_s"] for r in sf])
            D = np.array([r["D_m2"] for r in sf])
            rho = 1 - D / (2 * f["sigma_m"] ** 2)
            a2.plot(lag, rho, mk, ms=2.2, color=col, alpha=0.7, ls="none")
    lag = np.linspace(0, 600, 300)
    a2.plot(lag, np.exp(-lag / 60.0), color=INK, lw=1.2, label="G1 model, $\\tau$ = 60 s")
    a2.plot([], [], "o", color=C1, ms=2.2, label="log 1 (N, E)")
    a2.plot([], [], "s", color=C2, ms=2.2, label="log 2 (N, E)")
    a2.set_xlabel("Lag $\\Delta t$ [s]")
    a2.set_ylabel("Autocorrelation $1 - D(\\Delta t)/2\\hat\\sigma^2$")
    a2.set_ylim(-1.2, 1.1)
    a2.legend(loc="lower center", bbox_to_anchor=(0.5, 1.0), ncol=3, handlelength=1.0, columnspacing=0.8,
              borderaxespad=0.1)
    a2.set_title("(b) Autocorrelation from the structure function", loc="left", pad=TITLE_PAD)
    return ps.save(fig, "fig_gps_fit", OUT)


# ------------------------------------------------------------------ Fig. 14 field timeline
def fig_field_timeline(run_dir: Path):
    obs = list(csv.DictReader(open(run_dir / "obs.csv")))
    st = list(csv.DictReader(open(run_dir / "state.csv")))
    ev = [json.loads(x) for x in open(run_dir / "events.jsonl")]
    core = next(e for e in ev if e.get("event") == "phase" and e.get("phase") == "CORE")
    t0, zg = core["t"], core["z_ground"]
    ts = np.array([float(r["t"]) for r in st]) - t0
    z = np.array([float(r["z"]) for r in st]) - zg
    fig, (a1, a2) = ps.figure(0.9, 3.9, nrows=2, sharex=True, gridspec_kw={"height_ratios": [3, 1.3]})
    a1.plot(ts, z, color=INK2, lw=1.0, label="EKF height above the ground reference")
    for cam, tid, col, lab in (("front", "0", C1, "tag-derived, front camera, ID 0"),
                               ("down", "1", C2, "tag-derived, down camera, ID 1")):
        o = [(float(r["t"]) - t0, -json.loads(r["p_rel"])[2] + 0.22) for r in obs if r["camera"] == cam
             and r["tag_id"] == tid and float(r["t"]) >= t0 - 3]
        if o:
            a1.plot([x[0] for x in o], [x[1] for x in o], ".", ms=2, color=col, label=lab + " (+0.22 m rest height)")
    a1.set_ylabel("Height [m]")
    h_, l_ = a1.get_legend_handles_labels()
    ps.title_legend_top(fig, f"Field run {run_dir.name.split('_')[1]} (field, single run): height, state and "
                        "detections vs time", [], [])
    a1.legend(h_, l_, loc="lower left", bbox_to_anchor=(0.0, 1.02), ncol=1, borderaxespad=0.0, handlelength=1.2)
    tr = [(e["t"] - t0, e["to"]) for e in ev if e.get("event") == "transition"]
    tend = ts[-1]
    short = {"SEARCH_GUIDANCE": "S", "APPROACH": "AP", "HANDOFF": "H", "ALIGN": "AL", "DESCEND": "D",
             "TRACKED_DESCENT": "TD", "LAND": "LAND", "DONE": ""}
    cols = [C1, "#bcd6f5", "#9ab3d0", C3, "#a9dcbc", C4, "#d9c9ef", "#ffffff"]
    labs = []
    for i, (ta, s) in enumerate(tr):
        tb = tr[i + 1][0] if i + 1 < len(tr) else tend
        if tb > ta:
            a2.add_patch(Rectangle((ta, 1.2), tb - ta, 0.6, color=cols[i % len(cols)], alpha=0.8))
            if tb - ta > 0.6:
                labs.append((a2.text((ta + tb) / 2, 1.5, short.get(s, s), ha="center", va="center", color=INK),
                             ta, tb))
    for cam, tid, y, col in (("front", "0", 0.75, C1), ("down", "1", 0.3, C2)):
        tt = [float(r["t"]) - t0 for r in obs if r["camera"] == cam and r["tag_id"] == tid and float(r["t"]) >= t0 - 3]
        a2.vlines(tt, y - 0.15, y + 0.15, color=col, lw=0.4)
    a2.set_yticks([0.3, 0.75, 1.5])
    a2.set_yticklabels(["down ID 1", "front ID 0", "state"])
    a2.set_ylim(0, 2)
    a2.set_xlabel("Time since the pilot hand-over to the application [s]")
    a2.set_xlim(-3, tend)
    a2.grid(axis="y", visible=False)
    fig.canvas.draw()                               # a state label is drawn only where it fits inside its segment
    r = fig.canvas.get_renderer()
    for t, ta, tb in labs:
        bb = t.get_window_extent(r)
        x0p, x1p = a2.transData.transform([(ta, 0), (tb, 0)])[:, 0]
        if bb.x0 < x0p + 2 or bb.x1 > x1p - 2:
            t.remove()
    rep = ps.save(fig, "fig_field_timeline", OUT)
    rep["state_labels_drawn"] = [t.get_text() for t, _, _ in labs if t.axes is not None]
    return rep


# ------------------------------------------------------------------ Fig. 15 field touchdown
def fig_field_touchdown_2panel():
    F = REPO / "results/field_2026-11-30"
    runs = [r for r in csv.DictReader(open(F / "field_runs.csv")) if r["run_kind"] == "command"]
    est = {r["run"]: r for r in csv.DictReader(open(F / "touchdown_estimate/touchdown_estimate.csv")) if r.get("est_err_m")}
    fig, (a1, a2) = ps.figure(1.0, 3.6, ncols=2)
    num = lambda v: float(v) if v not in (None, "") else None
    for ax in (a1, a2):
        th = np.linspace(0, 2 * math.pi, 200)
        for rad in (10, 30):
            ax.plot(rad * np.cos(th), rad * np.sin(th), color=INK2, lw=0.7, ls="--")
        ax.plot([0], [0], "+", color=INK, ms=8)
        ax.set_aspect("equal")
        ax.set_xlabel("Right of travel [cm]")
    n_dir = n_mag = 0
    for r in runs:
        fwd, rgt = num(r["touchdown_fwd_m"]), num(r["touchdown_right_m"])
        fs = r["pilot_override"] == "True"
        if fwd is not None and rgt is not None:
            n_dir += 1
            a1.plot(100 * rgt, 100 * fwd, "s" if fs else "o", color=C2 if fs else C1, ms=5, mec="white", mew=0.5)
        else:
            n_mag += 1
    a1.set_title(f"(a) Manual, with direction (n = {n_dir};\n{n_mag} runs magnitude only, not shown)", loc="left")
    a1.set_ylabel("Beyond the tag along travel [cm]")
    for r in runs:
        e = est.get(r["run"])
        if not e:
            continue
        x, y, sg = 100 * float(e["est_right_m"]), 100 * float(e["est_fwd_m"]), 100 * float(e["sigma_est_m"])
        fs = r["pilot_override"] == "True"
        col = C2 if fs else C1
        a2.add_patch(plt.Circle((x, y), sg, fill=False, color=col, lw=0.5, alpha=0.5))
        a2.plot(x, y, "s" if fs else "o", color=col, ms=4, mec="white", mew=0.5)
    a2.set_title(f"(b) Log-based estimate, circles $1\\sigma$\n(n = {len(est)})", loc="left")
    for ax in (a1, a2):
        ax.set_xlim(-45, 45)
        ax.set_ylim(-45, 45)
    hl = [plt.Line2D([], [], ls="none", marker="o", color=C1, ms=5, mec="white", mew=0.5),
          plt.Line2D([], [], ls="none", marker="s", color=C2, ms=5, mec="white", mew=0.5),
          plt.Line2D([], [], ls="--", color=INK2, lw=0.7)]
    ps.title_legend_top(fig, None, hl, ["flown to touchdown by the app", "battery-failsafe LAND",
                                        "circles: 0.10 m and 0.30 m"], title_lines=0, bottom=0.03)
    return ps.save(fig, "fig_field_touchdown_2panel", OUT)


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
    global OUT
    ap = argparse.ArgumentParser()
    ap.add_argument("--field-runs", default=str(REPO / "data/field/2026-11-30"))
    ap.add_argument("--timeline-run", default="2026-11-30_F05_cmd")
    ap.add_argument("--out", default=str(ps.OUT))
    ap.add_argument("--only", nargs="*")
    a = ap.parse_args()
    OUT = Path(a.out)
    funcs = {"fig_architecture": fig_architecture, "fig_frames": fig_frames, "fig_gps_fit": fig_gps_fit,
             "fig_field_timeline": lambda: fig_field_timeline(Path(a.field_runs).expanduser() / a.timeline_run),
             "fig_field_touchdown_2panel": fig_field_touchdown_2panel}
    for k, fn in funcs.items():
        if a.only and k not in a.only:
            continue
        r = fn()
        print(k, "overlaps:", r["overlaps"] or "none", "size:", r["printed_size_in"],
              {kk: r[kk] for kk in r if kk in ("layout_in", "state_labels_drawn")})
    if not a.only:
        h = holm()
        for t in h["tests"]:
            if t["a"] == "hard_switch" and t["b"] == "perception_aware":
                print("Holm hard_switch vs perception_aware:", t)


if __name__ == "__main__":
    main()
