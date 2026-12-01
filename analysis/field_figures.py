#!/usr/bin/env python3
"""Field-result figures and the per-run table (paper style, vector PDF + PNG preview).

  python analysis/field_figures.py --runs results/field_2026-11-30/field_runs.csv \
      --passes results/field_2026-11-30/passes/passes.csv --out results/field_2026-11-30/figures [--label field]

Inputs are the outputs of analysis/process_field_runs.py (field_runs.csv: touchdown from the data sheet's
touchdown_fwd_cm / touchdown_right_cm) and analysis/field_passes.py (passes.csv). Nothing is typed in by hand.
Outputs:
  fig_field_touchdown.pdf   touchdown fwd vs right [cm] of the command runs, 0.10 m and 0.30 m circles; n, rates
  field_runs_table.csv/.tex per-run table: run, state path, tracked-descent exit reason, LAND height, touchdown
  fig_field_passes.pdf      observed overlap (> 0) / gap (< 0) along track vs flown height, with the size-aware
                            certificate m_full(h) at the mount tilt (band: mount +/- 3 deg) from the world folder, and
                            each pass's certificate at its own theta_eff
The certificate curve uses --world-dir (default field/pad/field_design: the field values).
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

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "analysis"))
from campaign_figures import C1, C2, INK, INK2, cp, plt  # noqa: E402
import field_passes as FP  # noqa: E402

C3 = "#2a9d55"
SHORT = {"SEARCH_GUIDANCE": "S", "APPROACH": "AP", "HANDOFF": "H", "ALIGN": "AL", "DESCEND": "D",
         "TRACKED_DESCENT": "TD", "LAND": "L", "DONE": "done", "LOST_LANDING": "LOST", "BACKOFF": "BO", "ABORT": "ABORT"}


def num(r, k):
    try:
        v = float(r.get(k, ""))
        return v if v == v else None
    except (TypeError, ValueError):
        return None


def save(fig, out, name):
    fig.savefig(out / f"{name}.pdf", bbox_inches="tight")
    fig.savefig(out / f"{name}.png", bbox_inches="tight", dpi=200)
    plt.close(fig)


def fig_touchdown(runs, out, label):
    cmd = [r for r in runs if r.get("run_kind") == "command"]
    taped = [r for r in cmd if num(r, "touchdown_fwd_m") is not None and num(r, "touchdown_right_m") is not None]
    fig, ax = plt.subplots(figsize=(3.6, 3.6))
    for rad, txt in ((10, "0.10 m"), (30, "0.30 m")):
        th = np.linspace(0, 2 * math.pi, 200)
        ax.plot(rad * np.cos(th), rad * np.sin(th), color=INK2, lw=0.8, ls="--")
        ax.text(rad * 0.71, rad * 0.71, txt, fontsize=7, color=INK2, ha="left", va="bottom")
    ov = [r for r in taped if r.get("pilot_override") == "True"]
    ok = [r for r in taped if r.get("pilot_override") != "True"]
    for grp, col, mk, lab in ((ok, C1, "o", "autonomous to touchdown"), (ov, C2, "s", "override (mode not set by the app)")):
        if grp:
            x = [100 * num(r, "touchdown_right_m") for r in grp]
            y = [100 * num(r, "touchdown_fwd_m") for r in grp]
            ax.scatter(x, y, s=22, color=col, marker=mk, edgecolors="white", linewidths=0.5, zorder=3,
                       label=f"{lab} (n = {len(grp)})")
    ax.scatter([0], [0], marker="+", s=60, color=INK, zorder=4)
    lim = max([35.0] + [abs(100 * num(r, k)) * 1.1 for r in taped for k in ("touchdown_fwd_m", "touchdown_right_m")])
    ax.set_xlim(-lim, lim)
    ax.set_ylim(-lim, lim)
    ax.set_aspect("equal")
    ax.set_xlabel("right of travel [cm]")
    ax.set_ylabel("beyond the tag along travel [cm]")
    okall = [r for r in cmd if r.get("pilot_override") != "True"]
    e_all = [num(r, "touchdown_err_m") for r in cmd if num(r, "touchdown_err_m") is not None]
    e = [num(r, "touchdown_err_m") for r in okall if num(r, "touchdown_err_m") is not None]
    ub = any(r.get("touchdown_err_is_upper_bound") == "True" for r in cmd)
    n, n_all = len(e), len(e_all)
    no_dir = [r for r in cmd if r not in taped and num(r, "touchdown_err_m") is not None]
    if no_dir:                                   # coarse sheets: magnitude or "under ~1 in" only, no direction
        ax.plot([], [], ls="none", label=f"magnitude only, not plotted (n = {len(no_dir)})")
    if n_all:
        # headline: ALL command runs (incl. runs ended by an autopilot override / failsafe); secondary: autonomous only
        k10, k30 = sum(v <= 0.10 for v in e_all), sum(v <= 0.30 for v in e_all)
        (l10, h10), (l30, h30) = cp(k10, n_all), cp(k30, n_all)
        a10, a30 = sum(v <= 0.10 for v in e), sum(v <= 0.30 for v in e)
        ax.set_title(f"Touchdown ({label}, all n = {n_all} runs)\n<= 0.10 m: {k10}/{n_all} [{l10:.2f}, {h10:.2f}]; "
                     f"<= 0.30 m: {k30}/{n_all} [{l30:.2f}, {h30:.2f}]; median {'<= ' if ub else ''}"
                     f"{np.median(e_all):.3f} m\n(without the {n_all - n} override runs: {a10}/{n} and {a30}/{n})",
                     fontsize=7.5, loc="left", color=INK)
    ax.legend(fontsize=6.5, loc="lower left")
    save(fig, out, "fig_field_touchdown")
    return {"n_command": len(cmd), "n_taped": len(taped), "n_override": len(ov), "n_autonomous": n, "n_all": n_all}


def fig_touchdown_compare(runs, est, out, label):
    """Per run: manual (coarse; upper bound where recorded as 'under ~1 in') vs log-based estimate +/- sigma."""
    cmd = [r for r in runs if r.get("run_kind") == "command"]
    e_by = {r["run"]: r for r in est}
    fig, ax = plt.subplots(figsize=(6.6, 2.9))
    ymax = 50.0
    for thr in (10, 30):
        ax.axhline(thr, color=INK2, lw=0.7, ls="--")
        ax.text(-0.55, thr + 0.6, f"{thr / 100:.2f} m", fontsize=6.5, color=INK2, ha="left")
    for i, r in enumerate(cmd):
        m = num(r, "touchdown_err_m")
        if m is not None:
            if r.get("touchdown_err_is_upper_bound") == "True":
                ax.scatter([i - 0.12], [100 * m], marker="v", s=24, color=C1, zorder=3)
            else:
                ax.scatter([i - 0.12], [100 * m], marker="o", s=22, color=C1, zorder=3)
        x = e_by.get(r["run"], {})
        ee, sg = num(x, "est_err_m"), num(x, "sigma_est_m")
        if ee is not None:
            ax.errorbar([i + 0.12], [100 * ee], yerr=[[min(100 * sg, 100 * ee)], [100 * sg]], fmt="s", ms=4,
                        mfc="white", mec=C2, ecolor=C2, elinewidth=0.8, capsize=2, zorder=3)
            if 100 * (ee + sg) > ymax:
                ax.text(i + 0.12, ymax - 1, f"+{100 * sg:.0f}", fontsize=5.5, color=C2, ha="center", va="top")
        if r.get("pilot_override") == "True":
            ax.text(i, -4.5, "FS", fontsize=6, color=INK, ha="center", va="top")
    ax.set_xticks(range(len(cmd)))
    ax.set_xticklabels([r["run"].split("_")[1] for r in cmd], fontsize=6.5)
    ax.set_xlim(-0.6, len(cmd) - 0.4)
    ax.set_ylim(-8, ymax)
    ax.set_ylabel("touchdown error [cm]")
    ax.scatter([], [], marker="o", s=22, color=C1, label="manual (tape/eye, inch resolution)")
    ax.scatter([], [], marker="v", s=24, color=C1, label="manual: 'under ~1 in' (upper bound)")
    ax.errorbar([], [], yerr=[], fmt="s", ms=4, mfc="white", mec=C2, ecolor=C2, label="log-based estimate +/- 1 sigma")
    ax.legend(fontsize=6, loc="upper center", bbox_to_anchor=(0.5, -0.12), ncol=3, frameon=False)
    ax.set_title(f"Touchdown error per run ({label}); FS = ArduPilot battery-failsafe LAND", fontsize=7.5, loc="left",
                 color=INK)
    save(fig, out, "fig_field_touchdown_compare")


def short_path(path, max_states=10):
    st = [SHORT.get(x, x) for x in (path or "").split("|") if x]
    if len(st) <= max_states:
        return "-".join(st)
    return (f"{'-'.join(st[:4])}-...-{'-'.join(st[-2:])} ({len(st)} states; LOST x{st.count('LOST')}, "
            f"BO x{st.count('BO')})")


def table(runs, out, est=None):
    est = {r["run"]: r for r in (est or [])}
    rows = []
    for r in runs:
        if r.get("run_kind") != "command":
            continue
        e = num(r, "touchdown_err_m")
        ub = r.get("touchdown_err_is_upper_bound") == "True"
        x = est.get(r["run"], {})
        st = [x for x in (r.get("path") or "").split("|") if x]
        notes = []
        if st.count("LOST_LANDING"):
            notes.append(f"LOST x{st.count('LOST_LANDING')}")
        if st.count("BACKOFF"):
            notes.append(f"BO x{st.count('BACKOFF')}")
        if r.get("pilot_override") == "True":
            notes.append("FS")
        if r.get("td_end_reason") == "td_touchdown_guard":
            notes.append("guard exit")
        rows.append({"run": r["run"].replace("2026-11-30_", "").replace("_cmd", ""), "path": short_path(r.get("path")),
                     "notes": ", ".join(notes) or "-",
                     "td_exit": (r.get("td_end_reason") or "-").replace("td_", ""),
                     "land_h_m": "-" if num(r, "td_land_h_m") is None else f"{num(r, 'td_land_h_m'):.2f}",
                     "override": "yes" if r.get("pilot_override") == "True" else "no",
                     "fwd_cm": "-" if num(r, "touchdown_fwd_m") is None else f"{100 * num(r, 'touchdown_fwd_m'):+.1f}",
                     "right_cm": "-" if num(r, "touchdown_right_m") is None else f"{100 * num(r, 'touchdown_right_m'):+.1f}",
                     "err_m": "-" if e is None else (f"<{e:.3f} (censored)" if ub else f"{e:.3f}"),
                     "est_m": "-" if num(x, "est_err_m") is None else f"{num(x, 'est_err_m'):.2f}",
                     "est_sigma_m": "-" if num(x, "sigma_est_m") is None else f"{num(x, 'sigma_est_m'):.2f}"})
    if not rows:
        return 0
    with open(out / "field_runs_table.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    esc = lambda s: str(s).replace("_", "\\_").replace("<", "$<$")
    est_cols = bool(est)
    lines = ["\\begin{tabular}{llrrrr" + ("r" if est_cols else "") + "}", "\\toprule",
             "Run & Notes & LAND $h$ [m] & Fwd [cm] & Right [cm] & Manual [m]"
             + (" & Log-based [m]" if est_cols else "") + " \\\\", "\\midrule"]
    for r in rows:
        lines.append(f"{r['run']} & {r['notes']} & "
                     f"{r['land_h_m']} & {r['fwd_cm']} & {r['right_cm']} & {esc(r['err_m'])}"
                     + (f" & {r['est_m']} $\\pm$ {r['est_sigma_m']}" if est_cols else "") + " \\\\")
    lines += ["\\bottomrule", "\\end{tabular}"]
    (out / "field_runs_table.tex").write_text("\n".join(lines) + "\n")
    (out / "README_table.md").write_text("State path abbreviations: " + ", ".join(f"{v} = {k}" for k, v in SHORT.items())
                                         + "\nTD exit: tracked-descent exit reason; LAND h: controller height estimate at"
                                         " the LAND request. Manual: tape/eye from the data sheet ('<' = recorded as under"
                                         " that value, no direction). Log-based: field_touchdown_estimate.py, +/- sigma."
                                         " (FS): the app's override latch fired (mode set by the autopilot, e.g. failsafe).\n")
    return len(rows)


def passes_summary(passes):
    """Numbers quoted in the text, per group (autonomous approaches / observe-mode passes)."""
    out = {}
    for kind in ("command", "observe"):
        S = [p for p in passes if (p.get("run_kind") == "command") == (kind == "command")
             and num(p, "observed_overlap_m") is not None]
        if kind == "command":
            S = [p for p in S if p.get("controller_state") == "APPROACH"]
        if not S:
            continue
        o = np.array([num(p, "observed_overlap_m") for p in S])
        c = np.array([num(p, "pred_m_full_at_flown_m") for p in S])
        pr = np.array([np.nan if num(p, "pred_overlap_projected_endpoint_attitude_m") is None
                       else num(p, "pred_overlap_projected_endpoint_attitude_m") for p in S])
        g = np.array([num(p, "gap_s") for p in S])
        th = np.array([num(p, "theta_eff_deg") for p in S])
        h1 = np.array([num(p, "h_tag_at_first_down_m") for p in S])
        k = int((g < 0).sum())
        lo, hi = cp(k, len(S))
        r3 = lambda v: [round(float(np.nanmin(v)), 3), round(float(np.nanmedian(v)), 3), round(float(np.nanmax(v)), 3)]
        out[kind] = {"n": len(S), "co_visible": k, "co_visible_ci95": [round(lo, 2), round(hi, 2)],
                     "gaps_s": sorted(round(float(x), 3) for x in g[g >= 0]),
                     "certificate_positive": int((c > 0).sum()), "observed_below_certificate": int((o < c).sum()),
                     "obs_minus_cert_min_med_max_m": r3(o - c),
                     "obs_minus_projection_median_m": round(float(np.nanmedian(o - pr)), 3),
                     "abs_obs_minus_projection_median_m": round(float(np.nanmedian(np.abs(o - pr))), 3),
                     "theta_eff_min_med_max_deg": r3(th), "h_first_down_min_med_max_m": r3(h1)}
    return out


def passes_table(passes, out):
    """LaTeX/CSV table of the passes with an overlap result (one row per pass)."""
    rows = []
    for p in passes:
        if num(p, "observed_overlap_m") is None:
            continue
        g = num(p, "gap_s")
        rows.append({"run": p["run"].split("_")[1] + (f"/{p['pass_index']}" if p.get("pass_index") not in (None, "1") else ""),
                     "kind": "auto" if p.get("run_kind") == "command" else "observe",
                     "state": SHORT.get(p.get("controller_state"), p.get("controller_state") or "-"),
                     "h_m": f"{num(p, 'h_flown_m'):.2f}", "theta_deg": f"{num(p, 'theta_eff_deg'):.1f}",
                     "overlap_m": f"{num(p, 'observed_overlap_m'):+.2f}",
                     "gap_s": "co-visible" if g is not None and g < 0 else f"{g:.2f} s",
                     "m_full_m": f"{num(p, 'pred_m_full_at_flown_m'):+.2f}",
                     "proj_m": "-" if num(p, "pred_overlap_projected_endpoint_attitude_m") is None
                     else f"{num(p, 'pred_overlap_projected_endpoint_attitude_m'):+.2f}"})
    if not rows:
        return 0
    with open(out / "field_passes_table.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    lines = ["\\begin{tabular}{lllcccccc}", "\\toprule",
             "Run & Mode & State & $h$ [m] & $\\theta_\\mathrm{eff}$ [deg] & Overlap [m] & Gap & $m_\\mathrm{full}$ [m] & "
             "Projection [m] \\\\", "\\midrule"]
    for r in rows:
        lines.append(" & ".join([r["run"], r["kind"], r["state"], r["h_m"], r["theta_deg"], r["overlap_m"], r["gap_s"],
                                 r["m_full_m"], r["proj_m"]]) + " \\\\")
    lines += ["\\bottomrule", "\\end{tabular}"]
    (out / "field_passes_table.tex").write_text("\n".join(lines) + "\n")
    return len(rows)


def fig_passes(passes, out, world_dir, label):
    lay = yaml.safe_load(open(Path(world_dir) / "layout.yaml"))
    cams = yaml.safe_load(open(Path(world_dir) / "cameras.yaml"))
    mount = float(cams["front"]["tilt_deg"])
    hs = np.linspace(1.5, 5.0, 80)
    fig, ax = plt.subplots(figsize=(4.8, 3.2))
    lo = [FP.certificate(lay, cams, h, mount - 3) for h in hs]
    hi = [FP.certificate(lay, cams, h, mount + 3) for h in hs]
    ax.fill_between(hs, lo, hi, color=C1, alpha=0.12, lw=0, label=f"certificate, mount {mount:.1f} $\\pm$ 3 deg")
    ax.plot(hs, [FP.certificate(lay, cams, h, mount) for h in hs], color=C1, lw=1.6)
    ax.axhline(0, color=INK2, lw=0.7)
    groups = (("command", C2, "o", "approach of autonomous runs"), ("manual", C3, "^", "observe-mode passes"))
    for kind, col, mk, lab in groups:
        sel = [p for p in passes if (p.get("run_kind") == "command") == (kind == "command")
               and num(p, "observed_overlap_m") is not None and num(p, "h_flown_m") is not None]
        if not sel:
            continue
        h = [num(p, "h_flown_m") for p in sel]
        ax.scatter(h, [num(p, "observed_overlap_m") for p in sel], s=20, color=col, marker=mk, edgecolors="white",
                   linewidths=0.5, zorder=3, label=f"observed, {lab} (n = {len(sel)})")
        pr = [num(p, "pred_m_full_at_flown_m") for p in sel]
        ax.scatter(h, pr, s=20, facecolors="none", edgecolors=col, marker=mk, linewidths=0.8, zorder=3,
                   label="certificate at the pass's own $\\theta_\\mathrm{eff}$")
        for x, a, b in zip(h, [num(p, "observed_overlap_m") for p in sel], pr):
            if b is not None:
                ax.plot([x, x], [a, b], color=col, lw=0.5, alpha=0.6)
    ax.set_xlabel("flown height above the tag plane (tag-derived) [m]")
    ax.set_ylabel("overlap (> 0) / gap (< 0) along track [m]")
    ax.set_title(f"Hand-over co-visibility ({label})", fontsize=8, loc="left", color=INK)
    ax.legend(fontsize=6, loc="upper left")
    save(fig, out, "fig_field_passes")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", required=True, help="field_runs.csv from process_field_runs.py")
    ap.add_argument("--passes", help="passes.csv from field_passes.py")
    ap.add_argument("--world-dir", default=str(REPO / "field/pad/field_design"))
    ap.add_argument("--out", required=True)
    ap.add_argument("--label", default="field")
    ap.add_argument("--estimate", help="touchdown_estimate.csv from field_touchdown_estimate.py (log-based)")
    ap.add_argument("--exclude-runs", nargs="*", default=[],
                    help="run names left out of the pass figure/table (e.g. a hand-carried observe run)")
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    runs = list(csv.DictReader(open(a.runs)))
    est = list(csv.DictReader(open(a.estimate))) if a.estimate else None
    info = {"label": a.label, "touchdown": fig_touchdown(runs, out, a.label), "table_rows": table(runs, out, est)}
    if a.estimate:
        fig_touchdown_compare(runs, list(csv.DictReader(open(a.estimate))), out, a.label)
    if a.passes:
        passes = [p for p in csv.DictReader(open(a.passes)) if p["run"] not in a.exclude_runs]
        fig_passes(passes, out, a.world_dir, a.label)
        info["passes_table_rows"] = passes_table(passes, out)
        info["passes_summary"] = passes_summary(passes)
        info["excluded_runs"] = a.exclude_runs
        info["n_passes"] = len(passes)
    (out / "figures.json").write_text(json.dumps(info, indent=1))
    print(json.dumps(info, indent=1))


if __name__ == "__main__":
    main()
