#!/usr/bin/env python3
"""Log-based touchdown estimate for field command runs (label `field`, ESTIMATED; not a measurement).

  python analysis/field_touchdown_estimate.py --runs data/field/2026-11-30 --bin data/field/2026-11-30/bin/*.bin \
      --runs-csv results/field_2026-11-30/field_runs.csv --out results/field_2026-11-30/touchdown_estimate
  python analysis/field_touchdown_estimate.py --sitl <batch runs dir> [...] --out <dir>    (validation vs ground truth)

Method (per run, all quantities in the EKF local frame, ENU):
  1. Landing-tag position p_T: median p_local of the down-camera ID 1 detections in the last 0.25 s before the LAST
     sighting t_L (p_local = vehicle position at the image time + the camera->tag vector, lever arms included).
  2. Touchdown time t_TD: start of the EKF height plateau after t_L: first time at which the height drops by less than
     4 cm over the next 0.4 s and is within 10 cm of the lowest later height. (After touchdown the EKF horizontal
     position can keep moving while the vehicle sits on the ground, so the plateau START is used.)
  3. Estimate e = p_vehicle(t_TD) - p_T (horizontal; the vehicle position is the Pixhawk/EKF origin = the point the
     tape measures under). Components: fwd = e.u (u = pad axis, landing -> guidance, measured from the down images
     that contain both tags, field_passes.pad_from_data), right = e.(u_y, -u_x).
  Uncertainty components (reported separately, and combined as a root-sum-square 'sigma_est'):
     s_meas  scatter (RMS about the median) of p_T over the last 5 sightings
     s_drift |v_d| (t_TD - t_L): EKF frame drift over the blind segment, v_d = apparent landing-tag velocity (linear
             fit of p_local over the last 2 s of sightings). Not corrected for in the primary estimate; the
             drift-corrected estimate is reported alongside.
     s_time  largest horizontal EKF displacement within [t_TD - 0.3 s, t_TD + 0.5 s] (touchdown-time uncertainty)
  The SITL mode applies the same estimator to SITL field-app runs and compares with Gazebo ground truth
  (summary.json metrics.touchdown_err_xy_m = vehicle - tag, world ENU), which gives an empirical error of the
  estimator in SITL (label ArduPilot-SITL; real EKF drift may differ).
With --bin, the dataflash logs are used for: the arm / mode timeline (each run mapped to its flight), the cause of
mode changes the app did not request (MODE reason, battery failsafe messages), and a cross-check of t_TD and of the
horizontal motion with XKF1 (EKF core 0) after aligning clocks (field_passes.align_offset).
No GPS coordinates are read or written (only EKF-local positions).
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import re
import sys
from datetime import datetime
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "analysis"))
import field_passes as FP  # noqa: E402

MODE_NAMES = {0: "STABILIZE", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED", 5: "LOITER", 6: "RTL", 9: "LAND"}
MODE_REASON = {1: "RC", 2: "GCS/companion", 4: "battery failsafe", 0: "unknown"}


def load_state(p: Path):
    rows = []
    for r in csv.DictReader(open(p)):
        try:
            rows.append((float(r["t"]), r["state"], float(r["x"]), float(r["y"]), float(r["z"])))
        except (ValueError, KeyError):
            continue
    t = np.array([r[0] for r in rows])
    xyz = np.array([r[2:] for r in rows])
    return t, xyz, [r[1] for r in rows]


def touchdown_time(t, z, t_from, drop=0.04, win=0.4, near=0.10):
    m = t >= t_from
    tt, zz = t[m], z[m]
    for i in range(len(tt)):
        j = np.searchsorted(tt, tt[i] + win)
        if j >= len(tt):
            break
        if zz[j] - zz[i] > -drop and zz[i] - zz[i:].min() < near:
            return float(tt[i])
    return None


def estimate(run_dir: Path, obs_dir: Path, lay, cams, t_from_event=None):
    """run_dir holds events/state/obs (field: the run folder; SITL: <run>/field_app)."""
    obs = FP.load_obs(obs_dir)
    lay_p, pad = FP.pad_from_data(obs, lay)
    a = lay_p["approach_yaw_enu_rad"]
    u = np.array([math.cos(a), math.sin(a)])
    rgt = np.array([u[1], -u[0]])
    t, xyz, states = load_state(obs_dir / "state.csv")
    ev = [json.loads(x) for x in open(obs_dir / "events.jsonl")]
    t_core = next((e["t"] for e in ev if e.get("event") == "phase" and e.get("phase") == "CORE"), None)
    t_land = next((e["t"] for e in ev if e.get("event") == "mode_request" and e.get("mode") == "LAND"), None)
    t_ovr = next((e["t"] for e in ev if e.get("event") == "phase" and e.get("phase") == "OVERRIDE"), None)
    t_handback = t_land if t_land is not None else t_ovr
    dn = sorted([o for o in obs if o["camera"] == "down" and o["id"] == 1 and (t_core is None or o["t"] >= t_core)],
                key=lambda o: o["t"])
    out = {"run": run_dir.name, **pad, "t_core": t_core, "t_handback": t_handback,
           "handback": "app LAND request" if t_land is not None else ("override" if t_ovr is not None else None)}
    if not dn or len(t) < 10:
        out["note"] = "no landing-tag sighting or no state log"
        return out, None
    t_L = dn[-1]["t"]
    last = [o for o in dn if o["t"] >= t_L - 0.25]
    p_T = np.median([o["p_local"][:2] for o in last], axis=0)
    l5 = np.array([o["p_local"][:2] for o in dn[-5:]])
    s_meas = float(np.sqrt(np.mean(np.sum((l5 - np.median(l5, axis=0)) ** 2, axis=1))))
    w = [o for o in dn if o["t"] >= t_L - 2.0]
    if len(w) >= 5:
        tw = np.array([o["t"] for o in w])
        pw = np.array([o["p_local"][:2] for o in w])
        v_d = np.array([np.polyfit(tw - tw[0], pw[:, k], 1)[0] for k in (0, 1)])
    else:
        v_d = np.zeros(2)
    t_TD = touchdown_time(t, xyz[:, 2], max(t_L, t_handback or t_L))
    if t_TD is None:
        out["note"] = "no height plateau before the end of the state log"
        return out, None
    p_V = np.array([np.interp(t_TD, t, xyz[:, k]) for k in (0, 1)])
    p_V_L = np.array([np.interp(t_L, t, xyz[:, k]) for k in (0, 1)])
    dt = t_TD - t_L
    e = p_V - p_T
    e_dc = p_V - (p_T + v_d * dt)
    win = (t >= t_TD - 0.3) & (t <= t_TD + 0.5)
    s_time = float(np.max(np.hypot(xyz[win, 0] - p_V[0], xyz[win, 1] - p_V[1]))) if win.any() else 0.0
    s_drift = float(np.linalg.norm(v_d) * dt)
    i_end = len(t) - 1
    out.update({
        "t_last_down_id1": round(t_L, 3), "t_touchdown_ekf": round(t_TD, 3), "blind_s": round(dt, 3),
        "h_tag_at_last_sighting_m": round(float(-dn[-1]["p_rel"][2]), 3),
        "state_at_last_sighting": next((s for tt, s in zip(t, states) if tt >= t_L), None),
        "offset_at_last_sighting_fwd_m": round(float((p_V_L - p_T) @ u), 4),
        "offset_at_last_sighting_right_m": round(float((p_V_L - p_T) @ rgt), 4),
        "ekf_motion_blind_fwd_m": round(float((p_V - p_V_L) @ u), 4),
        "ekf_motion_blind_right_m": round(float((p_V - p_V_L) @ rgt), 4),
        "est_fwd_m": round(float(e @ u), 4), "est_right_m": round(float(e @ rgt), 4),
        "est_err_m": round(float(np.linalg.norm(e)), 4),
        "est_dc_fwd_m": round(float(e_dc @ u), 4), "est_dc_right_m": round(float(e_dc @ rgt), 4),
        "est_dc_err_m": round(float(np.linalg.norm(e_dc)), 4),
        "drift_rate_mps": round(float(np.linalg.norm(v_d)), 4),
        "s_meas_m": round(s_meas, 4), "s_drift_m": round(s_drift, 4), "s_time_m": round(s_time, 4),
        "sigma_est_m": round(math.sqrt(s_meas ** 2 + s_drift ** 2 + s_time ** 2), 4),
        "ekf_motion_after_touchdown_to_log_end_m": round(float(np.hypot(*(xyz[i_end, :2] - p_V))), 4),
    })
    return out, {"u": u, "rgt": rgt, "t": t, "xyz": xyz, "p_T": p_T, "t_TD": t_TD, "t_L": t_L}


# ------------------------------------------------------------------ dataflash
def bin_start(path: Path):
    m = re.search(r"(\d{4}-\d{2}-\d{2})_(\d{2})-(\d{2})-(\d{2})", path.name)
    return datetime.strptime("".join(m.groups()), "%Y-%m-%d%H%M%S") if m else None


def read_bin(path: Path):
    from pymavlink import mavutil
    m = mavutil.mavlink_connection(str(path))
    k1, ev, mode, arm, msg, baro = [], [], [], [], [], []
    while True:
        x = m.recv_match(type=["XKF1", "EV", "MODE", "ARM", "MSG", "BARO"], blocking=False)
        if x is None:
            break
        d = x.to_dict()
        tt = d["TimeUS"] * 1e-6
        ty = x.get_type()
        if ty == "XKF1" and d.get("C", 0) == 0:
            k1.append((tt, d["PN"], d["PE"], d["PD"], d["VN"], d["VE"], d["VD"]))
        elif ty == "BARO" and d.get("I", 0) == 0:
            baro.append((tt, d["Alt"]))
        elif ty == "EV":
            ev.append((tt, d["Id"]))
        elif ty == "MODE":
            mode.append((tt, d["Mode"], d.get("Rsn", 0)))
        elif ty == "ARM":
            arm.append((tt, d["ArmState"]))
        elif ty == "MSG" and re.search(r"Battery|Failsafe|failsafe", d["Message"]):
            msg.append((tt, d["Message"]))
    return {"xkf1": np.array(k1), "baro": np.array(baro), "ev": ev, "mode": mode, "arm": arm, "msg": msg}


def flights(b):
    """arm cycles with the modes inside them."""
    out, cur = [], None
    arm = list(b["arm"])
    if arm and arm[0][1] == 0:                      # log began while armed (log starts at arming)
        arm.insert(0, (b["xkf1"][0, 0] if len(b["xkf1"]) else 0.0, 1))
    for tt, s in arm:
        if s == 1 and cur is None:
            cur = {"t_arm": tt}
        elif s == 0 and cur is not None:
            cur["t_disarm"] = tt
            out.append(cur)
            cur = None
    for f in out:
        f["modes"] = [(round(tt, 2), MODE_NAMES.get(md, str(md)), MODE_REASON.get(r, str(r)))
                      for tt, md, r in b["mode"] if f["t_arm"] - 0.1 <= tt <= f["t_disarm"]]
        f["battery_msgs"] = [m for tt, m in b["msg"] if f["t_arm"] <= tt <= f["t_disarm"] + 1]
        k = b["xkf1"]
        sel = (k[:, 0] >= f["t_arm"]) & (k[:, 0] <= f["t_disarm"]) if len(k) else []
        f["max_ekf_climb_m"] = round(float(-(k[sel, 3].min() - k[sel, 3][0])), 2) if len(k) and sel.any() else None
        f["guided"] = any(m[1] == "GUIDED" for m in f["modes"])
        # on-ground height change arm -> disarm (1 s medians right after arming / right before disarming)
        for key, arr, col, sgn in (("ekf", k, 3, -1.0), ("baro", b["baro"], 1, 1.0)):
            if len(arr):
                a0 = (arr[:, 0] >= f["t_arm"]) & (arr[:, 0] <= f["t_arm"] + 1.0)
                a1 = (arr[:, 0] >= f["t_disarm"] - 1.0) & (arr[:, 0] <= f["t_disarm"])
                f[f"{key}_change_arm_to_disarm_m"] = round(float(sgn * (np.median(arr[a1, col]) - np.median(arr[a0, col]))),
                                                          2) if a0.any() and a1.any() else None
    return out


def summarize_sitl(rows, out):
    R = [r for r in rows if r.get("est_minus_gt_m") is not None]
    res = {}
    for lvl in sorted({r.get("gps_level") for r in R}):
        v = [r for r in R if r.get("gps_level") == lvl]
        a = np.array([r["est_minus_gt_m"] for r in v])
        sg = np.array([r["sigma_est_m"] for r in v])
        gt = np.array([r["gt_err_m"] for r in v])
        e = np.array([r["est_err_m"] for r in v])
        res[lvl] = {"n": len(v), "batches": sorted({r["batch"] for r in v}),
                    "abs_err_median_m": round(float(np.median(a)), 3), "abs_err_p90_m": round(float(np.percentile(a, 90)), 3),
                    "abs_err_max_m": round(float(a.max()), 3), "within_1sigma": f"{int((a <= sg).sum())}/{len(v)}",
                    "within_2sigma": f"{int((a <= 2 * sg).sum())}/{len(v)}", "sigma_median_m": round(float(np.median(sg)), 3),
                    "gt_median_m": round(float(np.median(gt)), 3), "est_median_m": round(float(np.median(e)), 3),
                    "same_side_of_0.10m": f"{int(((e <= 0.10) == (gt <= 0.10)).sum())}/{len(v)}",
                    "blind_median_s": round(float(np.median([r["blind_s"] for r in v])), 2)}
    (out / "sitl_validation_summary.json").write_text(json.dumps(
        {"label": "ArduPilot-SITL", "estimator": "analysis/field_touchdown_estimate.py (primary, not drift-corrected)",
         "by_gps_level": res}, indent=1))


def summarize_field(rows, out, failsafe_runs=None):
    """Agreement with the manual values and the ranges quoted in the paper (field runs with an estimate)."""
    R = [r for r in rows if r.get("est_err_m") is not None]
    aut = [r for r in R if not r.get("battery_failsafe") and r.get("handback") == "app LAND request"]
    agree = []
    for r in R:
        me = r.get("manual_touchdown_err_m")
        if me in (None, ""):
            continue
        me, sg = float(me), r["sigma_est_m"]
        if r.get("manual_touchdown_fwd_m") not in (None, "") and r.get("manual_touchdown_right_m") not in (None, ""):
            d = math.hypot(r["est_fwd_m"] - float(r["manual_touchdown_fwd_m"]),
                           r["est_right_m"] - float(r["manual_touchdown_right_m"]))
            kind = "vector"
        elif r.get("manual_touchdown_err_is_upper_bound") == "True":
            d, kind = max(0.0, r["est_err_m"] - me), "upper_bound"
        else:
            d, kind = abs(r["est_err_m"] - me), "magnitude"
        agree.append({"run": r["run"], "kind": kind, "diff_m": round(d, 4), "within_1sigma": d <= sg,
                      "within_2sigma": d <= 2 * sg})
    rng = lambda k, rr: [round(float(min(x[k] for x in rr)), 3), round(float(np.median([x[k] for x in rr])), 3),
                         round(float(max(x[k] for x in rr)), 3)] if rr else None
    summ = {"label": "field (estimate)", "n_runs": len(R), "n_autonomous_to_touchdown": len(aut),
            "autonomous_min_median_max": {k: rng(k, aut) for k in ("h_tag_at_last_sighting_m", "blind_s", "sigma_est_m",
                                                                   "est_err_m")},
            "all_runs_min_median_max": {k: rng(k, R) for k in ("sigma_est_m", "ekf_motion_after_touchdown_to_log_end_m")},
            "manual_vs_estimate": {"n": len(agree), "within_1sigma": sum(a["within_1sigma"] for a in agree),
                                   "within_2sigma": sum(a["within_2sigma"] for a in agree), "per_run": agree}}
    (out / "touchdown_estimate_summary.json").write_text(json.dumps(summ, indent=1, default=str))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", help="field session folder (run folders below it)")
    ap.add_argument("--sitl", nargs="*", default=[], help="SITL batch run folders (validation)")
    ap.add_argument("--bin", nargs="*", default=[])
    ap.add_argument("--runs-csv", help="field_runs.csv (manual touchdown from the data sheet) for the comparison")
    ap.add_argument("--world-dir")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    rows = []
    if a.sitl:
        for bd in a.sitl:
            for r in sorted(Path(bd).expanduser().iterdir()):
                fa = r / "field_app"
                if not (fa / "obs.csv").exists() or not (r / "summary.json").exists():
                    continue
                meta, wd, lay, cams = FP.world(fa, a.world_dir)
                if not meta["args"].get("tracked_descent"):
                    continue
                est, aux = estimate(r, fa, lay, cams)
                s = json.loads((r / "summary.json").read_text())
                gt = s.get("metrics", {}).get("touchdown_err_xy_m")
                est.update({"label": "ArduPilot-SITL", "batch": Path(bd).name if Path(bd).name != "runs" else Path(bd).parent.name, "seed": s.get("seed"),
                            "gps_level": s.get("gps_level")})
                if gt is not None and aux is not None:
                    g = np.array(gt[:2])
                    est.update({"gt_fwd_m": round(float(g @ aux["u"]), 4), "gt_right_m": round(float(g @ aux["rgt"]), 4),
                                "gt_err_m": round(float(np.linalg.norm(g)), 4)})
                    for k in ("", "dc_"):
                        ef = np.array([est[f"est_{k}fwd_m"], est[f"est_{k}right_m"]])
                        est[f"est_{k}minus_gt_m"] = round(float(np.linalg.norm(ef - [est["gt_fwd_m"], est["gt_right_m"]])), 4)
                rows.append(est)
        name = "sitl_validation"
        summarize_sitl(rows, out)
    else:
        runs = sorted({Path(dp) for dp, _, fs in __import__("os").walk(Path(a.runs).expanduser(), followlinks=True)
                       if "meta.json" in fs})
        bins = [(Path(b), read_bin(Path(b))) for b in a.bin]
        alt = [(b["xkf1"][:, [0, 3]] * [1, -1], b["baro"]) for _, b in bins]
        cons = FP.clock_consensus(runs, alt) if bins else {}
        manual = {r["run"]: r for r in csv.DictReader(open(a.runs_csv))} if a.runs_csv else {}
        all_flights = []
        for bi, (bp, b) in enumerate(bins):
            for f in flights(b):
                f.update({"bin": bp.name, "bin_index": bi})
                all_flights.append(f)
        for d in runs:
            meta, wd, lay, cams = FP.world(d, a.world_dir)
            if not meta["args"].get("allow_commands"):
                continue
            ev = [json.loads(x) for x in open(d / "events.jsonl")] if (d / "events.jsonl").stat().st_size else []
            if not any(e.get("event") == "phase" and e.get("phase") == "CORE" for e in ev):
                rows.append({"label": "field", "run": d.name, "note": "no CORE phase (ground test)"})
                continue
            est, aux = estimate(d, d, lay, cams)
            est["label"] = "field"
            # flight mapping and dataflash cross-check
            if d.name in cons:
                bi, off = cons[d.name]
                bp, b = bins[bi]
                tb = est["t_core"] + off
                fl = next((f for f in all_flights if f["bin_index"] == bi and f["t_arm"] <= tb <= f["t_disarm"]), None)
                est.update({"bin": bp.name, "clock_offset_s": round(off, 3)})
                if fl:
                    fl["run"] = d.name
                    est.update({"flight_arm_t_bin": round(fl["t_arm"], 2), "flight_disarm_t_bin": round(fl["t_disarm"], 2),
                                "modes_bin": " ".join(f"{m[1]}({m[2]})" for m in fl["modes"]),
                                "battery_failsafe": any("Battery Failsafe" in m for m in fl["battery_msgs"]),
                                "battery_msgs": " | ".join(fl["battery_msgs"])})
                if aux is not None:
                    k = b["xkf1"]
                    tk = k[:, 0] - off                           # into app time
                    sel = (tk >= aux["t_L"] - 1) & (tk <= aux["t_TD"] + 3)
                    if sel.sum() > 10:
                        e_ = np.c_[k[sel, 2], k[sel, 1]]          # ENU x = east = PE, y = north = PN
                        z_ = -k[sel, 3]
                        t_TD_b = touchdown_time(tk[sel], z_, aux["t_L"])
                        ev17 = [tt - off for tt, i in b["ev"] if i == 17 and aux["t_L"] <= tt - off <= aux["t_TD"] + 10]
                        ev18 = [tt - off for tt, i in b["ev"] if i == 18 and aux["t_L"] <= tt - off <= aux["t_TD"] + 10]
                        est["t_touchdown_bin_minus_state_s"] = None if t_TD_b is None else round(t_TD_b - aux["t_TD"], 3)
                        est["land_maybe_after_td_s"] = round(ev17[0] - aux["t_TD"], 2) if ev17 else None
                        est["land_complete_after_td_s"] = round(ev18[0] - aux["t_TD"], 2) if ev18 else None
                        # blind-segment horizontal motion from XKF1 vs state.csv (same EKF, different log path)
                        pL = np.array([np.interp(aux["t_L"], tk[sel], e_[:, i]) for i in (0, 1)])
                        pT = np.array([np.interp(aux["t_TD"], tk[sel], e_[:, i]) for i in (0, 1)])
                        mb = pT - pL
                        est["bin_ekf_motion_blind_fwd_m"] = round(float(mb @ aux["u"]), 4)
                        est["bin_ekf_motion_blind_right_m"] = round(float(mb @ aux["rgt"]), 4)
            m = manual.get(d.name, {})
            for k in ("touchdown_fwd_m", "touchdown_right_m", "touchdown_err_m", "touchdown_err_is_upper_bound",
                      "sheet_touchdown_manual_verbatim"):
                est[f"manual_{k.replace('sheet_', '')}"] = m.get(k)
            rows.append(est)
        tl = []
        for f in all_flights:
            tl.append({"bin": f["bin"], "t_arm": round(f["t_arm"], 2), "t_disarm": round(f["t_disarm"], 2),
                       "duration_s": round(f["t_disarm"] - f["t_arm"], 1), "max_ekf_climb_m": f["max_ekf_climb_m"],
                       "guided": f["guided"], "modes": " ".join(f"{m[1]}({m[2]})" for m in f["modes"]),
                       "battery_msgs": " | ".join(f["battery_msgs"]),
                       "ekf_change_arm_to_disarm_m": f.get("ekf_change_arm_to_disarm_m"),
                       "baro_change_arm_to_disarm_m": f.get("baro_change_arm_to_disarm_m"), "run": f.get("run", "")})
        with open(out / "flight_timeline.csv", "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=list(tl[0]))
            w.writeheader()
            w.writerows(tl)
        name = "touchdown_estimate"
        summarize_field(rows, out)
    with open(out / f"{name}.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
        w.writeheader()
        w.writerows(rows)
    print(f"wrote {out / name}.csv ({len(rows)} rows)")


if __name__ == "__main__":
    main()
