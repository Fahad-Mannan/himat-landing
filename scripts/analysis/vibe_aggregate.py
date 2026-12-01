#!/usr/bin/env python3
"""Aggregate VIBE records from the MQTT-flight logs (label field; Holybro Pixhawk 6X on this drone).

PRIVACY: the logs contain flight-site coordinates. This script reads ONLY VIBE and BARO records and writes
aggregates (no positions, no timestamps of day, no coordinates). Approved 2026-11-27 (aggregates only).

  scripts/analysis/vibe_aggregate.py data/mqtt_logs/flight_logs/*.bin --out results/vibe/vibe_aggregate.json

VIBE.VibeX/Y/Z = ArduPilot's vibration metric: standard deviation of the primary accelerometer (m/s^2) after a
high-pass (~5 Hz) on the raw IMU rate (AP_InertialSensor::calc_vibration_and_clipping). Clip = accumulated
accelerometer clipping count. Airborne = BARO.Alt > baro_air_m (relative to the log's first BARO sample).
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from pymavlink import mavutil


def read(path):
    f = mavutil.mavlink_connection(str(path), dialect="ardupilotmega")
    vib, baro = [], []
    while True:
        m = f.recv_match(type=["VIBE", "BARO"])
        if m is None:
            break
        d = m.to_dict()
        if m.get_type() == "VIBE":
            if d.get("IMU", 0) == 0:
                vib.append((d["TimeUS"] * 1e-6, d["VibeX"], d["VibeY"], d["VibeZ"], d.get("Clip", 0)))
        elif d.get("I", 0) == 0:
            baro.append((d["TimeUS"] * 1e-6, d["Alt"]))
    return np.array(vib), np.array(baro)


def label(p):
    """'F1_session1_2026-11-22_16-19-46' -> 'F1_session1' (drop date and time of day)."""
    import re
    return re.split(r"_\d{4}-\d{2}-\d{2}", Path(p).stem.split("__")[0])[0]


def agg(a):
    if len(a) == 0:
        return None
    return {"n": int(len(a)), "median": round(float(np.median(a)), 3), "p95": round(float(np.percentile(a, 95)), 3),
            "max": round(float(np.max(a)), 3)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("logs", nargs="+")
    ap.add_argument("--baro-air-m", type=float, default=1.5)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    res = {"label": "field", "script": "scripts/analysis/vibe_aggregate.py", "units": "m/s^2 (VIBE), counts (Clip)",
           "airborne_definition": f"BARO.Alt - first BARO.Alt > {a.baro_air_m} m", "logs": {}}
    pooled = {"x": [], "y": [], "z": []}
    for p in a.logs:
        vib, baro = read(p)
        if len(vib) == 0 or len(baro) == 0:
            res["logs"][label(p)] = {"note": "no VIBE/BARO"}
            continue
        alt = np.interp(vib[:, 0], baro[:, 0], baro[:, 1] - baro[0, 1])
        air = alt > a.baro_air_m
        e = {"airborne_s_approx": round(float(np.sum(np.diff(vib[:, 0])[air[1:]])), 1),
             "clip_total": int(vib[-1, 4] - vib[0, 4])}
        for k, i in (("x", 1), ("y", 2), ("z", 3)):
            e[f"vibe_{k}_air"] = agg(vib[air, i])
            e[f"vibe_{k}_ground"] = agg(vib[~air, i])
            pooled[k] += vib[air, i].tolist()
        res["logs"][label(p)] = e                          # flight label only (no date / time of day)
    res["pooled_airborne"] = {k: agg(np.array(v)) for k, v in pooled.items()}
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(a.out).write_text(json.dumps(res, indent=1))
    print(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
