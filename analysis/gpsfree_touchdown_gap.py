#!/usr/bin/env python3
"""GPS-free batch C (ArduPilot-SITL): time from the last tag measurement to touchdown, last external-navigation
message (dataflash VISP) before touchdown, and EKF3 timeout status (XKF4.TS, core 0) in that interval.

  python analysis/gpsfree_touchdown_gap.py --runs ~/himat/data/batches/C_gpsfree_certified_G1/runs \
      --out results/gpsfree_touchdown_gap
Touchdown time: summary.json metrics.touchdown_t (Gazebo ground truth); tags.csv and the SITL dataflash share the sim
clock. XKF4.TS bits: 0 position, 1 velocity, 2 height, 3 magnetometer, 4 airspeed, 5 drag timeout.
"""
import argparse, csv, glob, json, statistics as st
from pathlib import Path
from pymavlink import mavutil


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    rows = []
    for d in sorted(glob.glob(str(Path(a.runs).expanduser() / "*"))):
        s = json.load(open(d + "/summary.json"))
        td = s["metrics"]["touchdown_t"]
        lt = max(float(r["t"]) for r in csv.DictReader(open(d + "/tags.csv")) if float(r["t"]) <= td)
        m = mavutil.mavlink_connection(d + "/sitl/logs/00000001.BIN")
        lv, ts, n_visp_after = None, 0, 0
        while True:
            x = m.recv_match(type=["VISP", "XKF4"])
            if x is None:
                break
            t = x.TimeUS / 1e6
            if x.get_type() == "VISP":
                if t <= td:
                    lv = t
                else:
                    n_visp_after += 1
            elif x.C == 0 and lt <= t <= td:
                ts |= int(x.TS)
        rows.append({"run": Path(d).name, "variant": s["variant"], "last_tag_to_touchdown_s": round(td - lt, 3),
                     "last_extnav_to_touchdown_s": round(td - lv, 3), "extnav_msgs_after_touchdown": n_visp_after,
                     "xkf4_ts_bits_last_tag_to_touchdown": ts,
                     "position_timeout": bool(ts & 1), "velocity_timeout": bool(ts & 2)})
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    with open(out / "gpsfree_touchdown_gap.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    g = lambda k: [r[k] for r in rows]
    summ = {"label": "ArduPilot-SITL", "n": len(rows),
            "last_tag_to_touchdown_s_min_med_max": [min(g("last_tag_to_touchdown_s")), st.median(g("last_tag_to_touchdown_s")), max(g("last_tag_to_touchdown_s"))],
            "last_extnav_to_touchdown_s_min_med_max": [min(g("last_extnav_to_touchdown_s")), st.median(g("last_extnav_to_touchdown_s")), max(g("last_extnav_to_touchdown_s"))],
            "runs_with_position_timeout": sum(g("position_timeout")), "runs_with_velocity_timeout": sum(g("velocity_timeout")),
            "ts_bits_seen": sorted(set(g("xkf4_ts_bits_last_tag_to_touchdown")))}
    (out / "summary.json").write_text(json.dumps(summ, indent=1) + "\n")
    print(json.dumps(summ, indent=1))


if __name__ == "__main__":
    main()
