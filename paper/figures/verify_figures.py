#!/usr/bin/env python3
"""Check the corrected paper figures: overlap check (from paper_style.save) and plotted data identical to the original
figure code (data coordinates; lines, markers, scatter, error bars, rectangles, circles, images).

  python paper/figures/verify_figures.py --base <git ref of the original scripts> --batches ~/himat/data/batches \
      --field-runs ~/himat/data/field/2026-11-30

The original figures are re-created in memory (nothing is written to the repository) from:
  paper/figures/make_paper_figures.py and make_paper_extras.py at --base (Figs. 3-6, 10, 14, 15),
  analysis/campaign_figures.py fig_tilt / fig_naive (Figs. 7, 8; raw batch data),
  analysis/figures_overnight_2026_11_28.py fig_main_set error figures (Fig. 9, both panels; raw batch data),
  analysis/field_figures.py fig_passes (Fig. 12).
Writes paper/figures/corrected/figure_checks.json.
"""
from __future__ import annotations

import argparse
import csv
import json
import subprocess
import sys
import tempfile
import types
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(REPO / "analysis"))
sys.path.insert(0, str(REPO / "sim"))
import paper_style as ps  # noqa: E402
import matplotlib.figure  # noqa: E402

CAP = {}
_orig_savefig = matplotlib.figure.Figure.savefig


def _capture(self, fname, *a, **k):
    CAP.setdefault(Path(str(fname)).stem, ps.plotted_data(self))


def old_module(ref, rel):
    src = subprocess.run(["git", "-C", str(REPO), "show", f"{ref}:{rel}"], capture_output=True, text=True,
                         check=True).stdout
    m = types.ModuleType(Path(rel).stem + "_old")
    m.__file__ = str(REPO / rel)
    exec(compile(src, str(REPO / rel), "exec"), m.__dict__)
    return m


def originals(ref, batches, field_runs):
    matplotlib.figure.Figure.savefig = _capture
    try:
        mf = old_module(ref, "paper/figures/make_paper_figures.py")
        mf.fig_geometry()
        mf.fig_margin_vs_tilt()
        mf.fig_tracked_vs_blind()
        me = old_module(ref, "paper/figures/make_paper_extras.py")
        me.fig_frames()
        me.fig_gps_fit()
        me.fig_field_timeline(Path(field_runs) / "2026-11-30_F05_cmd")
        me.fig_field_touchdown_2panel()
        import campaign_figures as cf
        import figures_overnight_2026_11_28 as fo
        import field_figures as ff
        with tempfile.TemporaryDirectory() as d:
            cf.fig_tilt(Path(batches), Path(d))
            cf.fig_naive(Path(batches), Path(d))
            fo.fig_main_set(Path(batches), Path(d), ["FD_main_G2"], "ArduPilot-SITL, G2", "fig_FD_G2", "Field design, G2")
            fo.fig_main_set(Path(batches), Path(d), ["FD_main_G1_core", "FD_main_G1_rest"], "ArduPilot-SITL, G1",
                            "fig_FD_G1", "Field design, G1")
            passes = [p for p in csv.DictReader(open(REPO / "results/field_2026-11-30/passes/passes.csv"))
                      if p["run"] != "2026-11-30_F01_observe"]
            ff.fig_passes(passes, Path(d), str(REPO / "field/pad/field_design"), "field")
    finally:
        matplotlib.figure.Figure.savefig = _orig_savefig
    out = dict(CAP)
    out["fig_FD_errors"] = out.pop("fig_FD_G2_error") + out.pop("fig_FD_G1_error")
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--base", required=True)
    ap.add_argument("--batches", default=str(Path("~/himat/data/batches").expanduser()))
    ap.add_argument("--field-runs", default=str(Path("~/himat/data/field/2026-11-30").expanduser()))
    a = ap.parse_args()
    before = originals(a.base, a.batches, a.field_runs)
    import make_paper_figures as F
    import make_paper_extras as E
    F.OUT = E.OUT = ps.OUT
    new = {"fig_geometry": F.fig_geometry, "fig_margin_vs_tilt": F.fig_margin_vs_tilt, "fig_tilt_sweep": F.fig_tilt_sweep,
           "fig_naive_vs_cert": F.fig_naive_vs_cert, "fig_FD_errors": F.fig_fd_errors,
           "fig_tracked_vs_blind": F.fig_tracked_vs_blind, "fig_field_passes": F.fig_field_passes,
           "fig_architecture": E.fig_architecture, "fig_frames": E.fig_frames, "fig_gps_fit": E.fig_gps_fit,
           "fig_field_timeline": lambda: E.fig_field_timeline(Path(a.field_runs) / "2026-11-30_F05_cmd"),
           "fig_field_touchdown_2panel": E.fig_field_touchdown_2panel}
    res = {}
    for k, fn in new.items():
        r = fn()
        res[k] = {"overlaps": r["overlaps"], "printed_size_in": r["printed_size_in"],
                  **{kk: r[kk] for kk in r if kk not in ("overlaps", "printed_size_in", "data")}}
        if k in before:
            res[k]["data_vs_original"] = ps.compare_data(before[k], r["data"])
        else:
            res[k]["data_vs_original"] = "diagram redrawn from the specification (no plotted data)"
    (ps.OUT / "figure_checks.json").write_text(json.dumps(res, indent=1, default=float))
    for k, v in res.items():
        d = v["data_vs_original"]
        print(f"{k:28s} overlaps: {len(v['overlaps'])}  style issues: {v['style'] or 'none'}  data: "
              + (d if isinstance(d, str) else f"identical={d['identical']} ({d['n_before']} vs {d['n_after']} items)"
                 + ("" if d["identical"] else f" missing={d['missing']} extra={d['extra']}")))


if __name__ == "__main__":
    main()
