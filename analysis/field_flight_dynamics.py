#!/usr/bin/env python3
"""Per-run autopilot dynamics from the dataflash logs (label `field`), for the window the companion controlled the
vehicle (CORE start -> LAND request or override): throttle out (CTUN.ThO), attitude tracking error
(|des - actual| roll/pitch, ATT), lag of the vehicle velocity behind the velocity setpoint (cross-correlation of
PSCN/PSCE TVN/TVE vs VN/VE, 0-1.5 s), battery voltage minimum and charge used (BAT), vibration (VIBE, IMU 0).
Clock offsets come from field_touchdown_estimate.py (touchdown_estimate.csv: bin, clock_offset_s).

  python analysis/field_flight_dynamics.py --runs data/field/2026-11-30 --bin-dir data/field/2026-11-30/bin \
      --estimate results/field_2026-11-30/touchdown_estimate/touchdown_estimate.csv \
      --out results/field_2026-11-30/flight_dynamics.csv
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np


def read(path):
    from pymavlink import mavutil
    m = mavutil.mavlink_connection(str(path))
    d = {k: [] for k in ("N", "E", "ATT", "CTUN", "BAT", "VIBE")}
    while True:
        x = m.recv_match(type=["PSCN", "PSCE", "ATT", "CTUN", "BAT", "VIBE"], blocking=False)
        if x is None:
            break
        r = x.to_dict()
        t = r["TimeUS"] * 1e-6
        ty = x.get_type()
        if ty == "PSCN":
            d["N"].append((t, r["TVN"], r["VN"]))
        elif ty == "PSCE":
            d["E"].append((t, r["TVE"], r["VE"]))
        elif ty == "ATT":
            d["ATT"].append((t, r["DesRoll"] - r["Roll"], r["DesPitch"] - r["Pitch"]))
        elif ty == "CTUN":
            d["CTUN"].append((t, r["ThO"]))
        elif ty == "BAT" and r.get("Inst", 0) == 0:
            d["BAT"].append((t, r["Volt"], r.get("CurrTot", np.nan)))
        elif ty == "VIBE" and r.get("IMU", 0) == 0:
            d["VIBE"].append((t, r["VibeX"], r["VibeY"], r["VibeZ"], r["Clip"]))
    return {k: np.array(v) for k, v in d.items()}


def lag(X, a, b, max_s=1.5):
    s = (X[:, 0] >= a) & (X[:, 0] <= b)
    if s.sum() < 20:
        return None
    tv, v = X[s, 1] - X[s, 1].mean(), X[s, 2] - X[s, 2].mean()
    dt = float(np.median(np.diff(X[s, 0])))
    ks = range(0, int(max_s / dt))
    return round(dt * max(ks, key=lambda k: float(np.dot(tv[:len(tv) - k], v[k:]) / (len(tv) - k))), 2)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", required=True)
    ap.add_argument("--bin-dir", required=True)
    ap.add_argument("--estimate", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    est = [r for r in csv.DictReader(open(a.estimate)) if r.get("bin")]
    cache, rows = {}, []
    for e in est:
        if e["bin"] not in cache:
            cache[e["bin"]] = read(Path(a.bin_dir) / e["bin"])
        b, off = cache[e["bin"]], float(e["clock_offset_s"])
        ev = [json.loads(x) for x in open(Path(a.runs).expanduser() / e["run"] / "events.jsonl")]
        t0 = next(x["t"] for x in ev if x.get("event") == "phase" and x.get("phase") == "CORE") + off
        t1 = next(x["t"] for x in ev if x.get("event") in ("mode_request", "pilot_override")) + off
        w = lambda A: A[(A[:, 0] >= t0) & (A[:, 0] <= t1)]
        att, ct, bat, vib = w(b["ATT"]), w(b["CTUN"]), w(b["BAT"]), w(b["VIBE"])
        rows.append({"label": "field", "run": e["run"], "window_s": round(t1 - t0, 1),
                     "tho_median": round(float(np.median(ct[:, 1])), 3), "tho_p95": round(float(np.percentile(ct[:, 1], 95)), 3),
                     "att_err_p95_deg": round(float(np.percentile(np.hypot(att[:, 1], att[:, 2]), 95)), 2),
                     "vel_lag_n_s": lag(b["N"], t0, t1), "vel_lag_e_s": lag(b["E"], t0, t1),
                     "batt_volt_min": round(float(bat[:, 1].min()), 2), "batt_mah_used_end": round(float(bat[:, 2].max()), 0),
                     "vibe_p95_xyz": "/".join(str(int(round(v))) for v in np.percentile(vib[:, 1:4], 95, axis=0)),
                     "clip_increase": int(vib[:, 4].max() - vib[:, 4].min())})
    with open(a.out, "w", newline="") as fh:
        wr = csv.DictWriter(fh, fieldnames=list(rows[0]))
        wr.writeheader()
        wr.writerows(rows)
    for r in rows:
        print(r)


if __name__ == "__main__":
    main()
