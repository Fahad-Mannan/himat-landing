#!/usr/bin/env python3
"""Per-run field report (label `field`): one row per command run with the controller path, both hand-overs, the
tracked-descent exit, LAND height, detection rates / latency in flight, EKF-vs-baro height change, the flight it maps to
in the dataflash log and the cause of any mode change the app did not request. Raw logs stay in data/.

  python analysis/field_run_report.py --runs data/field/2026-11-30 --field-dir results/field_2026-11-30

Reads (all produced by the other field scripts): <field-dir>/field_runs.csv (process_field_runs.py),
<field-dir>/passes/passes.csv (field_passes.py), <field-dir>/touchdown_estimate/{touchdown_estimate,flight_timeline}.csv
(field_touchdown_estimate.py). Writes <field-dir>/run_report.csv and run_report.md.
Definitions:
  pilot_handover_h_rel_m  EKF height above the ground reference (z_ground, frozen at arming) when the app took over
  handoff_h_tag_m         tag-derived height at the first down-camera landing-tag (ID 1) detection (front -> down)
  front_id0_frac_approach detections of ID 0 by the front camera / (15 Hz cap x time) from CORE start to the first down ID 1
  down_id1_frac_descent   detections of ID 1 by the down camera / (15 Hz cap x time) from ALIGN to tracked-descent start
                          (or the override)
  latency                 image time -> detection arrival in the app (obs.csv latency_s), median / p95, in CORE
  lost_landing_tag_h_m    tag-derived height at the last down ID 1 detection
Pi CPU temperature / throttling: not logged by the app (no field in events.jsonl / meta.json).
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np

CAP = 15.0
SHORT = {"SEARCH_GUIDANCE": "S", "APPROACH": "AP", "HANDOFF": "H", "ALIGN": "AL", "DESCEND": "D",
         "TRACKED_DESCENT": "TD", "LAND": "L", "DONE": "done", "LOST_LANDING": "LOST", "BACKOFF": "BO", "ABORT": "ABORT"}


def rd(p):
    return {r["run"]: r for r in csv.DictReader(open(p))} if Path(p).exists() else {}


def f(x, nd=3):
    try:
        v = float(x)
        return None if v != v else round(v, nd)
    except (TypeError, ValueError):
        return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", required=True)
    ap.add_argument("--field-dir", required=True)
    a = ap.parse_args()
    fd = Path(a.field_dir)
    fr = rd(fd / "field_runs.csv")
    te = rd(fd / "touchdown_estimate" / "touchdown_estimate.csv")
    tl = {r["run"]: r for r in csv.DictReader(open(fd / "touchdown_estimate" / "flight_timeline.csv")) if r["run"]}
    ps = {}
    for r in csv.DictReader(open(fd / "passes" / "passes.csv")):
        if r.get("controller_state") == "APPROACH" and r["run"] not in ps:
            ps[r["run"]] = r
    rows = []
    for name, r in fr.items():
        if r.get("run_kind") != "command":
            continue
        d = Path(a.runs).expanduser() / name
        ev = [json.loads(x) for x in open(d / "events.jsonl")]
        obs = list(csv.DictReader(open(d / "obs.csv")))
        tr = [e for e in ev if e.get("event") == "transition"]
        core = next(e for e in ev if e.get("event") == "phase" and e.get("phase") == "CORE")
        t_core = core["t"]
        t_align = next(e["t"] for e in tr if e["to"] == "ALIGN")
        tds = next((e for e in ev if e.get("event") == "tracked_descent_start"), None)
        tde = next((e for e in ev if e.get("event") == "tracked_descent_end"), None)
        ovr = next((e for e in ev if e.get("event") == "pilot_override"), None)
        t_end_desc = tds["t"] if tds else (ovr["t"] if ovr else None)
        dn1 = [o for o in obs if o["camera"] == "down" and o["tag_id"] == "1" and float(o["t"]) >= t_core]
        fr0 = [o for o in obs if o["camera"] == "front" and o["tag_id"] == "0" and float(o["t"]) >= t_core]
        t_first_dn = float(dn1[0]["t"]) if dn1 else None
        fr_all = [o for o in obs if o["camera"] == "front" and o["tag_id"] == "0"]
        k_c = int(np.argmin([abs(float(o["t"]) - t_core) for o in fr_all])) if fr_all else None
        h_tag_core = -json.loads(fr_all[k_c]["p_rel"])[2] if k_c is not None else None
        n_f = sum(t_core <= float(o["t"]) <= t_first_dn for o in fr0) if t_first_dn else None
        n_d = sum(t_align <= float(o["t"]) <= t_end_desc for o in dn1) if t_end_desc else None
        lat = {c: np.array([float(o["latency_s"]) for o in obs if o["camera"] == c and float(o["t"]) >= t_core])
               for c in ("front", "down")}
        trs = [e["to"] for e in tr]
        # front vs down height of the tag plane at co-visibility (pairs within 0.1 s); tag plane z (EKF) over the flight
        fa = np.array([(float(o["t"]), -json.loads(o["p_rel"])[2]) for o in fr0]) if fr0 else np.zeros((0, 2))
        dh = []
        for o in dn1:
            if len(fa):
                k = int(np.argmin(np.abs(fa[:, 0] - float(o["t"]))))
                if abs(fa[k, 0] - float(o["t"])) < 0.1:
                    dh.append(fa[k, 1] - (-json.loads(o["p_rel"])[2]))
        zt = [json.loads(o["p_local"])[2] for o in dn1]
        st = [(float(x["t"]), float(x["z"])) for x in csv.DictReader(open(d / "state.csv"))]
        st_t, st_z = np.array([x[0] for x in st]), np.array([x[1] for x in st])

        def vz_ekf(t0, t1):
            m = (st_t >= t0) & (st_t <= t1)
            return float(np.polyfit(st_t[m], st_z[m], 1)[0]) if m.sum() >= 3 else None

        def vz_tag(t0, t1):
            w = [(float(o["t"]), -json.loads(o["p_rel"])[2]) for o in dn1 if t0 <= float(o["t"]) <= t1]
            return float(np.polyfit([x[0] for x in w], [x[1] for x in w], 1)[0]) if len(w) >= 3 else None
        t_tde = tde["t"] if tde else None
        # after an override: how long the vehicle held height before descending (EKF z 0.15 m below its value 0.5 s in)
        hold = h_ovr = None
        if ovr:
            z0 = float(np.interp(ovr["t"] + 0.5, st_t, st_z))
            later = st_t[(st_t > ovr["t"] + 0.5) & (st_z < z0 - 0.15)]
            hold = float(later[0] - ovr["t"]) if len(later) else None
            prev = [o for o in dn1 if float(o["t"]) <= ovr["t"]]
            h_ovr = -json.loads(prev[-1]["p_rel"])[2] if prev else None
        p = ps.get(name, {})
        e = te.get(name, {})
        fl = tl.get(name, {})
        cause = None
        if ovr:
            cause = "battery failsafe (ArduPilot LAND)" if e.get("battery_failsafe") == "True" else \
                f"mode {ovr.get('mode')} not requested by the app (cause not in the dataflash timeline)"
        row = {
            "label": "field", "run": name.replace("2026-11-30_", ""),
            "flight_in_bin": f"{fl.get('bin', '')} arm {fl.get('t_arm', '')} s",
            "path": "-".join(SHORT.get(s, s) for s in trs),
            "n_lost_landing": trs.count("LOST_LANDING"), "n_backoff": trs.count("BACKOFF"),
            "pilot_handover_h_rel_m": f(core.get("h_rel"), 2), "z_ground_m": f(core.get("z_ground"), 2),
            "h_tag_front_at_handover_m": f(h_tag_core, 2),
            # tag-derived height minus (EKF height above the ground reference + base_link rest height 0.22 m)
            "h_tag_minus_ekf_rel_at_handover_m": f(h_tag_core - (core["h_rel"] + 0.22), 2) if h_tag_core is not None else None,
            "handoff_h_tag_m": f(p.get("h_tag_at_first_down_m"), 2),
            "handoff_innovation_m": f(next((e.get("innovation_m") for e in ev if e.get("event") == "handoff_done"), None), 3),
            "core_to_handoff_s": f(t_first_dn - t_core, 2) if t_first_dn else None,
            "handoff_gap_s": f(p.get("gap_s"), 3), "handoff_overlap_m": f(p.get("observed_overlap_m"), 3),
            "h_front_minus_down_covis_median_m": round(float(np.median(dh)), 3) if dh else None,
            "n_covis_pairs": len(dh),
            "landing_tag_z_ekf_change_m": round(float(np.median(zt[-5:]) - np.median(zt[:5])), 2) if len(zt) >= 10 else None,
            "td_exit": tde.get("reason") if tde else None,
            "land_h_est_m": f(tde.get("h_est"), 3) if tde else None,
            "land_h_ekf_m": f(tde.get("h_ekf"), 3) if tde else None,
            "land_h_tag_est_m": f(tde.get("h_tag_est"), 3) if tde else None,
            "land_landing_tag_age_s": f(tde.get("landing_age"), 2) if tde else None,
            "td_guard_vz_mean_mps": f(tde.get("vz_mean_guard"), 3) if tde else None,
            "override_cause": cause,
            "override_state": ovr.get("state") if ovr else None,
            "h_tag_at_override_m": f(h_ovr, 2), "override_hold_before_descent_s": f(hold, 1),
            "td_exit_vz_ekf_mps": f(vz_ekf(t_tde - 0.3, t_tde), 3) if t_tde else None,
            "td_exit_vz_tag_mps": f(vz_tag(t_tde - 0.3, t_tde), 3) if t_tde else None,
            "err_est_max_align_descend_m": f(max([float(x["err_est"]) for x in csv.DictReader(open(d / "state.csv"))
                                                  if x["state"] in ("DESCEND", "LOST_LANDING") and x["err_est"] != "nan"]
                                                 or [float("nan")]), 3),
            "vcmd_xy_max_descend_mps": f(max([float(np.hypot(float(x["vx"]), float(x["vy"])))
                                              for x in csv.DictReader(open(d / "state.csv"))
                                              if x["state"] in ("DESCEND", "LOST_LANDING") and x["vx"] != "nan"]
                                             or [float("nan")]), 2),
            "lost_landing_tag_h_m": f(e.get("h_tag_at_last_sighting_m"), 2),
            "blind_s": f(e.get("blind_s"), 2),
            "front_id0_frac_approach": round(n_f / (CAP * (t_first_dn - t_core)), 3) if n_f is not None else None,
            "down_id1_frac_descent": round(n_d / (CAP * (t_end_desc - t_align)), 3) if n_d is not None else None,
            "det_front_rate_hz": f(r.get("det_front_rate_hz"), 2), "det_down_rate_hz": f(r.get("det_down_rate_hz"), 2),
            "latency_front_p50_ms": round(1000 * float(np.median(lat["front"])), 1) if len(lat["front"]) else None,
            "latency_front_p95_ms": round(1000 * float(np.percentile(lat["front"], 95)), 1) if len(lat["front"]) else None,
            "latency_down_p50_ms": round(1000 * float(np.median(lat["down"])), 1) if len(lat["down"]) else None,
            "latency_down_p95_ms": round(1000 * float(np.percentile(lat["down"], 95)), 1) if len(lat["down"]) else None,
            "dm_median_front_id0": f(r.get("decision_margin_median_front_id0"), 1),
            "dm_median_down_id1": f(r.get("decision_margin_median_down_id1"), 1),
            "ekf_change_arm_to_disarm_m": f(fl.get("ekf_change_arm_to_disarm_m"), 2),
            "baro_change_arm_to_disarm_m": f(fl.get("baro_change_arm_to_disarm_m"), 2),
            "pi_cpu_temp": "not logged",
            "manual_err_m": f(r.get("touchdown_err_m"), 4),
            "manual_is_upper_bound": r.get("touchdown_err_is_upper_bound"),
            "manual_verbatim": r.get("sheet_touchdown_manual_verbatim"),
            "est_err_m": f(e.get("est_err_m"), 3), "est_sigma_m": f(e.get("sigma_est_m"), 3),
            "est_fwd_m": f(e.get("est_fwd_m"), 3), "est_right_m": f(e.get("est_right_m"), 3),
        }
        rows.append(row)
    with open(fd / "run_report.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    cols = ["run", "path", "pilot_handover_h_rel_m", "handoff_h_tag_m", "handoff_overlap_m", "td_exit", "land_h_est_m",
            "land_h_tag_est_m", "override_cause", "lost_landing_tag_h_m", "blind_s", "front_id0_frac_approach",
            "down_id1_frac_descent", "latency_front_p50_ms", "latency_down_p50_ms", "manual_err_m", "est_err_m",
            "est_sigma_m"]
    md = ["| " + " | ".join(cols) + " |", "|" + "---|" * len(cols)]
    for r in rows:
        md.append("| " + " | ".join("" if r[c] is None else str(r[c]) for c in cols) + " |")
    (fd / "run_report.md").write_text("Label: field (n = %d command runs). Path abbreviations: %s. Pi CPU temperature / "
                                      "throttling: not logged.\n\n" % (len(rows), ", ".join(f"{v} = {k}" for k, v in SHORT.items()))
                                      + "\n".join(md) + "\n")
    print("\n".join(md))


if __name__ == "__main__":
    main()
