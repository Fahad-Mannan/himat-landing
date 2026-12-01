#!/usr/bin/env python3
"""Fit a horizontal GPS error model from armed, on-ground, stationary segments of ArduPilot logs.

Label: field (Holybro M10 GPS on the HiMAT/MQTT drone). PRIVACY: the logs contain flight-site
coordinates. This script converts positions to local metres relative to the window mean and outputs
ONLY aggregate statistics (no coordinates, no means, no absolute times other than boot-relative
window bounds). Logs live in data/mqtt_logs/ (git-ignored) and are never committed.

Method
  1. GPS instance 0 samples with TimeUS/1e6 in [t0, t1], BARO.Alt (instance 0, interpolated) < baro_max
     and GPS Spd < spd_max.
  2. Contiguous chunks: split where consecutive selected samples are > gap_s apart.
  3. Local N/E [m] relative to the window mean (WGS84 radii at the mean latitude).
  4. Pooled SD N, SD E, 2D RMS, peak-to-peak; per-chunk SD.
  5. First-order Gauss-Markov fit per axis via the structure function over all sample pairs in the
     window (pairs across chunks too; the vehicle was not moved):
        D(dt) = E[(x(t+dt) - x(t))^2] = 2 sigma^2 (1 - exp(-dt / tau))
     tau is poorly constrained by short chunks; the profile range (SSE <= 1.25 * min) is reported.

  scripts/analysis/fit_gps_noise.py            # the two windows given by Fahad (2026-11-27)
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np
from pymavlink import DFReader

REPO = Path(__file__).resolve().parents[2]
LOGDIR = REPO / "data" / "mqtt_logs" / "flight_logs"
WINDOWS = [  # (log file, t0, t1, baro_max_m, spd_max_mps) from Fahad, 2026-11-27
    ("F1_session1_2026-11-22_16-19-46.bin", 1391.0, 2075.0, 1.2, 0.15),
    ("session2_not-in-paper_2026-11-23_13-19-43.bin", 1051.0, 1423.0, 4.5, 0.15),
]


def read(path):
    f = DFReader.DFReader_binary(str(path), zero_time_base=False)
    gps, baro, gpa = [], [], []
    while True:
        m = f.recv_match(type=["GPS", "BARO", "GPA"])
        if m is None:
            break
        if getattr(m, "I", 0) != 0:
            continue
        t = m.TimeUS * 1e-6
        if m.get_type() == "GPS":
            gps.append((t, m.Lat, m.Lng, m.Spd, m.NSats, m.HDop, m.Status))
        elif m.get_type() == "BARO":
            baro.append((t, m.Alt))
        else:
            gpa.append((t, m.HAcc))
    return np.array(gps, float), np.array(baro, float), np.array(gpa, float)


def wgs84_radii(lat_rad):
    a, e2 = 6378137.0, 6.69437999014e-3
    s = math.sin(lat_rad)
    rn = a / math.sqrt(1 - e2 * s * s)                 # prime vertical
    rm = a * (1 - e2) / (1 - e2 * s * s) ** 1.5        # meridional
    return rm, rn


def gm_fit(t, x, max_lag):
    """Structure-function fit of sigma, tau for one axis."""
    dt = np.abs(t[:, None] - t[None, :])
    dx2 = (x[:, None] - x[None, :]) ** 2
    iu = np.triu_indices(len(t), 1)
    dt, dx2 = dt[iu], dx2[iu]
    sel = dt <= max_lag
    dt, dx2 = dt[sel], dx2[sel]
    edges = np.unique(np.concatenate([np.arange(0.2, 5, 0.4), np.arange(5, 60, 2.5), np.arange(60, max_lag + 10, 10)]))
    lag_c, D, n = [], [], []
    for lo, hi in zip(edges[:-1], edges[1:]):
        k = (dt >= lo) & (dt < hi)
        if k.sum() >= 20:
            lag_c.append(dt[k].mean()); D.append(dx2[k].mean()); n.append(int(k.sum()))
    lag_c, D, n = np.array(lag_c), np.array(D), np.array(n)
    taus = np.exp(np.linspace(np.log(2), np.log(2000), 400))
    sse = []
    sig2 = []
    for tau in taus:
        g = 2 * (1 - np.exp(-lag_c / tau))
        w = np.sqrt(n)
        s2 = float(np.sum(w * g * D) / np.sum(w * g * g))     # weighted LS for sigma^2 given tau
        sig2.append(s2)
        sse.append(float(np.sum(w * (D - s2 * g) ** 2)))
    sse = np.array(sse)
    i = int(np.argmin(sse))
    ok = taus[sse <= 1.25 * sse[i]]
    return {"sigma_m": round(math.sqrt(sig2[i]), 3), "tau_s": round(float(taus[i]), 1),
            "tau_profile_range_s": [round(float(ok.min()), 1), round(float(ok.max()), 1)],
            "tau_at_bound": bool(i in (0, len(taus) - 1)),
            "structure_fn": [{"lag_s": round(float(a), 2), "D_m2": round(float(b), 4), "n_pairs": int(c)}
                             for a, b, c in zip(lag_c, D, n)]}


HIST_EDGES = np.arange(-2.0, 2.0001, 0.1)


def analyse(fname, t0, t1, baro_max, spd_max, gap_s, max_lag):
    gps, baro, gpa = read(LOGDIR / fname)
    g = gps[(gps[:, 0] >= t0) & (gps[:, 0] <= t1)]
    b_alt = np.interp(g[:, 0], baro[:, 0], baro[:, 1])
    g = g[(b_alt < baro_max) & (g[:, 3] < spd_max) & (g[:, 6] >= 3)]
    t = g[:, 0]
    lat0 = math.radians(np.mean(g[:, 1]))
    rm, rn = wgs84_radii(lat0)
    N = np.radians(g[:, 1] - np.mean(g[:, 1])) * rm
    E = np.radians(g[:, 2] - np.mean(g[:, 2])) * rn * math.cos(lat0)
    del g  # no coordinates beyond this point
    breaks = np.where(np.diff(t) > gap_s)[0]
    starts = np.concatenate([[0], breaks + 1]); ends = np.concatenate([breaks + 1, [len(t)]])
    chunks = []
    for a, b in zip(starts, ends):
        if b - a < 2:
            continue
        chunks.append({"duration_s": round(float(t[b - 1] - t[a]), 1), "n": int(b - a),
                       "sd_n_m": round(float(np.std(N[a:b], ddof=1)), 3),
                       "sd_e_m": round(float(np.std(E[a:b], ddof=1)), 3)})
    sdn, sde = float(np.std(N, ddof=1)), float(np.std(E, ddof=1))
    gw = gpa[(gpa[:, 0] >= t0) & (gpa[:, 0] <= t1)] if len(gpa) else np.zeros((0, 2))
    sats_hdop = gps[(gps[:, 0] >= t0) & (gps[:, 0] <= t1)]
    return {
        "log": fname, "window_s_since_boot": [t0, t1], "baro_max_m": baro_max, "spd_max_mps": spd_max,
        "gps_rate_hz": round(float(1 / np.median(np.diff(t))), 2),
        "n_samples": int(len(t)), "data_s": round(float(sum(c["duration_s"] for c in chunks)), 1),
        "n_chunks": len(chunks), "chunks": chunks,
        "sd_n_m": round(sdn, 3), "sd_e_m": round(sde, 3), "rms_2d_m": round(math.hypot(sdn, sde), 3),
        "p2p_n_m": round(float(np.ptp(N)), 2), "p2p_e_m": round(float(np.ptp(E)), 2),
        "max_2d_dev_from_mean_m": round(float(np.max(np.hypot(N, E))), 2),
        "chunk_sd_range_m": [round(min(min(c["sd_n_m"], c["sd_e_m"]) for c in chunks), 3),
                             round(max(max(c["sd_n_m"], c["sd_e_m"]) for c in chunks), 3)],
        "nsats_median": float(np.median(sats_hdop[:, 4])), "hdop_median": float(np.median(sats_hdop[:, 5])),
        "gpa_hacc_median_m": round(float(np.median(gw[:, 1])), 3) if len(gw) else None,
        "gm_fit_n": gm_fit(t, N, max_lag), "gm_fit_e": gm_fit(t, E, max_lag),
        # aggregate histogram of the deviations from the window mean (counts only; for the paper figure)
        "hist_edges_m": [round(float(x), 2) for x in HIST_EDGES],
        "hist_n_counts": [int(c) for c in np.histogram(N, HIST_EDGES)[0]],
        "hist_e_counts": [int(c) for c in np.histogram(E, HIST_EDGES)[0]],
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--gap-s", type=float, default=1.5)
    ap.add_argument("--logdir", help="folder with the MQTT-flight .bin logs (default: <repo>/data/mqtt_logs/flight_logs)")
    ap.add_argument("--max-lag-s", type=float, default=600.0)
    ap.add_argument("--out", default=str(REPO / "results" / "gps_noise" / "fit_gps_noise.json"))
    args = ap.parse_args()
    global LOGDIR
    if args.logdir:
        LOGDIR = Path(args.logdir).expanduser()
    res = {"label": "field", "receiver": "Holybro M10 GPS (u-blox M10)", "script": "scripts/analysis/fit_gps_noise.py",
           "method": __doc__.split("Method")[1].split("scripts/")[0].strip(), "gap_s": args.gap_s,
           "windows": [analyse(*w, args.gap_s, args.max_lag_s) for w in WINDOWS]}
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    Path(args.out).write_text(json.dumps(res, indent=1))
    for w in res["windows"]:
        print(f"{w['log'][:40]}: {w['data_s']} s in {w['n_chunks']} chunks @ {w['gps_rate_hz']} Hz, "
              f"SD N {w['sd_n_m']} E {w['sd_e_m']} m, 2D RMS {w['rms_2d_m']} m, p2p N {w['p2p_n_m']} E {w['p2p_e_m']} m, "
              f"chunk SD {w['chunk_sd_range_m']} m, sats {w['nsats_median']}, HDOP {w['hdop_median']}, "
              f"HAcc {w['gpa_hacc_median_m']} m")
        for ax in ("n", "e"):
            f = w[f"gm_fit_{ax}"]
            print(f"   GM fit {ax.upper()}: sigma {f['sigma_m']} m, tau {f['tau_s']} s "
                  f"(profile {f['tau_profile_range_s']} s{', AT BOUND' if f['tau_at_bound'] else ''})")
        print("   chunks:", [(c["duration_s"], c["sd_n_m"], c["sd_e_m"]) for c in w["chunks"]])
    print(f"-> {args.out}")


if __name__ == "__main__":
    main()
