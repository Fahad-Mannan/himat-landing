#!/usr/bin/env python3
"""Entry window for GPS-denied use (label: theory). Start positions along the approach line from which the guidance
tag is acquired by the front camera at the approach height: the acquisition condition of the certificate (C2:
all four black-edge corners inside the real calibrated front image, mean edge >= 30 px, viewing angle <= 73 deg, the
sim placeholders), checked with the existing analysis/design_tool.acquisition() and the inputs of
analysis/certify_nominal.py (bench calibrations and lever arms). Also reports the analytic far bound of Eq. thmax
(geometry.feasibility_full_tag theta_max >= effective tilt).

The certificate is 2-D along the approach line: the lateral half-width of the window is NOT modelled by this code.

  python analysis/entry_window.py --out results/entry_window_field_design
"""
import argparse
import json
from pathlib import Path

import numpy as np

from certify_nominal import CI, LEV, S_G, _full
from design_tool import acquisition


def window(h, mount, pitches, step=0.01, r_lo=0.5, r_hi=25.0):
    Rs = np.round(np.arange(r_lo, r_hi + 1e-9, step), 4)
    ok = [all(acquisition(h, R, tilt=mount, pitch=p, lens=CI["front_lens"], s_g=S_G, x_f=LEV["x_front"],
                          z_f=LEV["z_front"])[0] for p in pitches) for R in Rs]
    good = Rs[np.array(ok)]
    if good.size == 0:
        return None
    # contiguous check
    contiguous = bool(np.allclose(np.diff(good), step)) if good.size > 1 else True
    return {"R_min_m": float(good.min()), "R_max_m": float(good.max()), "contiguous": contiguous}


def analytic_far(h, mount, band, step=0.01):
    R, last = 1.0, None
    while R <= 25.0:
        if mount + band <= _full(h, mount + band, R)["theta_max_full_tag_deg"]:
            last = R
        R = round(R + step, 4)
    return last


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--h", type=float, default=4.0)
    ap.add_argument("--mount", type=float, default=49.0)
    ap.add_argument("--band", type=float, default=3.0)
    a = ap.parse_args()
    out = {"label": "theory", "h_app_m": a.h, "mount_deg": a.mount, "pitch_band_deg": a.band,
           "ranges_are": "horizontal distance from base_link to the guidance-tag centre along the approach line",
           "pitch0": window(a.h, a.mount, [0.0]),
           "all_pitch_in_band": window(a.h, a.mount, list(np.linspace(-a.band, a.band, 7))),
           "analytic_far_bound_eq_thmax_at_mount_plus_band_m": analytic_far(a.h, a.mount, a.band),
           "landing_tag_offset_m": 0.65,
           "lateral_half_width": "not modelled (2-D certificate)"}
    Path(a.out).mkdir(parents=True, exist_ok=True)
    (Path(a.out) / "entry_window.json").write_text(json.dumps(out, indent=2) + "\n")
    print(json.dumps(out, indent=2))


if __name__ == "__main__":
    main()
