#!/usr/bin/env python3
"""Field-app runs -> the same metrics as the SITL batches where a field equivalent exists (label `field`).

  python analysis/process_field_runs.py --runs data/field/<date> --datasheet data/field/<date>/field_datasheet.csv \
      --out results/field_<date>

Input: one folder per run (as written by field/himat_field/app.py: meta.json, events.jsonl, obs.csv, state.csv),
anywhere below --runs; the data sheet (field/field_datasheet_template.csv columns) joined on `run`. Output:
field_runs.csv (one row per run) and summary.json. Raw logs stay in data/ (git-ignored).

Metric names and definitions (SITL name where identical in meaning):
  path                      controller state sequence, '|'-joined (as SITL)
  n_backoff                 number of BACKOFF entries (as SITL)
  touchdown_fwd_m / _right_m TAPE (data sheet touchdown_fwd_cm / touchdown_right_cm): from the landing-tag centre to the
                            point under the Pixhawk centre (plumb line); fwd + = beyond the tag along the approach,
                            right + = right of the direction of travel
  touchdown_err_m           = hypot(fwd, right) from the tape (SITL: Gazebo ground truth). If the sheet also has
                            touchdown_err_cm it is cross-checked (touchdown_err_sheet_mismatch_cm)
  run_kind                  observe_carried (never above 1 m) | observe_flight | command | command_no_core (ground test)
  td_end_reason / td_land_h_m  tracked descent: exit reason (td_height / td_blind_timeout / td_touchdown_guard) and
                            the controller's height estimate at the LAND request
  success_10cm / _30cm      touchdown_err_m <= 0.10 / 0.30 and touchdown detected (data sheet `touchdown` = yes)
  core_to_align_s           CORE start -> first ALIGN (as analysis/field_app_compare.py)
  time_to_land_entry_from_core_s  CORE start -> LAND mode request (SITL equivalent: land_entry_t - t_core; SITL's
                            time_to_land_from_core_s is to ground-truth touchdown, which the field does not have)
  err_est_at_land_entry_m   controller's own horizontal error estimate at LAND entry (NOT ground truth)
  det_<cam>_rate_hz         median rate of frames with >= 1 detection, per camera, while in CORE
  detection_gap_s           first down ID 1 - last front ID 0 before it (0 if co-visible; as campaign_figures)
  covis_obs_field_s         summed time in CORE with front ID 0 and down ID 1 both detected within 0.2 s (field
                            definition; the SITL coverage logger's covis_observed_s is not computed the same way)
  pilot_override            True if the pilot or a failsafe took over (phase OVERRIDE) and the state then
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np

LABEL = "field"
LABEL_RUN = LABEL


def load_events(d):
    p = d / "events.jsonl"
    return [json.loads(x) for x in open(p)] if p.exists() else []


def load_obs(d):
    p = d / "obs.csv"
    if not p.exists() or p.stat().st_size == 0:
        return []
    return [{"t": float(r["t"]), "camera": r["camera"], "tag_id": int(r["tag_id"]), "range": float(r["range"]),
             "dm": float(r.get("decision_margin") or "nan")} for r in csv.DictReader(open(p))]


def rate(ts):
    ts = np.unique(np.asarray(ts))
    return round(float(1.0 / np.median(np.diff(ts))), 3) if len(ts) > 2 else None


def process_run(d: Path):
    meta = json.loads((d / "meta.json").read_text())
    ev = load_events(d)
    obs = load_obs(d)
    tr = [e for e in ev if e.get("event") == "transition"]
    t_core = next((e["t"] for e in ev if e.get("event") == "phase" and e.get("phase") == "CORE"), None)
    t_align = next((e["t"] for e in tr if e.get("to") == "ALIGN"), None)
    t_land = next((e["t"] for e in ev if e.get("event") == "mode_request"), None)
    ovr = next((e for e in ev if e.get("event") == "pilot_override"), None)
    a = meta.get("args", {})
    zs = [float(np.asarray(json.loads(r["p_local"]))[2] - np.asarray(json.loads(r["p_rel"]))[2])
          for r in csv.DictReader(open(d / "obs.csv"))] if (d / "obs.csv").exists() and (d / "obs.csv").stat().st_size else []
    mode = "command" if a.get("allow_commands") else "observe"
    kind = "command" if mode == "command" else ("observe_flight" if zs and max(zs) >= 1.0 else "observe_carried")
    if mode == "command" and t_core is None:
        kind = "command_no_core"                 # e.g. props-off ground test: the app never took control
    td_end = next((e for e in ev if e.get("event") == "tracked_descent_end"), None)
    row = {"label": LABEL_RUN, "run": d.name, "mode": mode, "run_kind": kind,
           "max_ekf_alt_m": round(max(zs), 2) if zs else None,
           "tracked_descent": next((e.get("tracked_descent") for e in ev if e.get("event") == "app_start"), None),
           "td_end_reason": td_end.get("reason") if td_end else None,
           "td_land_h_m": round(float(td_end["h_est"]), 3) if td_end and td_end.get("h_est") is not None else None,
           "n_guard_events": sum(e.get("event") == "tracked_descent_end" and e.get("reason") == "td_touchdown_guard" for e in ev),
           "pilot_takeoff": a.get("pilot_takeoff"), "config": Path(a.get("config", "")).name,
           "time_local": meta.get("time_local"),
           "path": "|".join(e["to"] for e in tr), "n_backoff": sum(e.get("to") == "BACKOFF" for e in tr),
           "final_state": next((e.get("state") for e in reversed(ev) if e.get("event") == "app_stop"), None),
           "pilot_override": ovr is not None, "override_mode": ovr.get("mode") if ovr else None,
           "override_state": ovr.get("state") if ovr else None,
           "core_to_align_s": None if None in (t_core, t_align) else round(t_align - t_core, 3),
           "time_to_land_entry_from_core_s": None if None in (t_core, t_land) else round(t_land - t_core, 3)}
    # controller estimate at LAND entry (state.csv err_est, nearest row)
    sp = d / "state.csv"
    if t_land is not None and sp.exists():
        st = [r for r in csv.DictReader(open(sp)) if r.get("err_est") not in (None, "", "nan")]
        if st:
            i = int(np.argmin([abs(float(r["t"]) - t_land) for r in st]))
            row["err_est_at_land_entry_m"] = round(float(st[i]["err_est"]), 4)
            row["h_at_land_entry_m"] = round(float(st[i]["h"]), 3)
    # detections (in CORE when the core ran; else all)
    t0 = t_core if t_core is not None else -np.inf
    oc = [o for o in obs if o["t"] >= t0]
    fr = sorted(o["t"] for o in oc if o["camera"] == "front" and o["tag_id"] == 0)
    dn = sorted(o["t"] for o in oc if o["camera"] == "down" and o["tag_id"] == 1)
    row["det_front_rate_hz"] = rate([o["t"] for o in oc if o["camera"] == "front"])
    row["det_down_rate_hz"] = rate([o["t"] for o in oc if o["camera"] == "down"])
    row["n_obs_front_id0"], row["n_obs_down_id1"] = len(fr), len(dn)
    row["first_down_id1_range_m"] = next((round(o["range"], 3) for o in oc if o["camera"] == "down"
                                          and o["tag_id"] == 1), None)
    if fr and dn:
        before = [t for t in fr if t <= dn[0]]
        row["detection_gap_s"] = round(dn[0] - before[-1], 3) if before else None
        fa = np.array(fr)
        both = [t for t in dn if np.min(np.abs(fa - t)) <= 0.2]
        dt = float(np.median(np.diff(np.unique(dn)))) if len(dn) > 2 else 0.0
        row["covis_obs_field_s"] = round(len(both) * dt, 3)        # summed overlap time, not first-to-last
    for cam, tid in (("front", 0), ("down", 1)):
        dm = [o["dm"] for o in oc if o["camera"] == cam and o["tag_id"] == tid]
        row[f"decision_margin_median_{cam}_id{tid}"] = round(float(np.median(dm)), 1) if dm else None
    return row


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", required=True)
    ap.add_argument("--datasheet")
    ap.add_argument("--out", required=True)
    ap.add_argument("--label", default=LABEL, help="origin label (field; ArduPilot-SITL when testing on SITL runs)")
    a = ap.parse_args()
    global LABEL_RUN
    LABEL_RUN = a.label
    runs = sorted({Path(dp) for dp, _, fs in __import__("os").walk(Path(a.runs).expanduser(), followlinks=True)
                   if "meta.json" in fs})
    sheet = {r["run"]: r for r in csv.DictReader(open(a.datasheet))} if a.datasheet else {}
    rows = []
    for d in runs:
        row = process_run(d)
        s = sheet.get(d.name, {})
        for k, v in s.items():
            if k != "run":
                row[f"sheet_{k}"] = v
        def num(k):
            try:
                return float(s.get(k, "")) / 100.0
            except ValueError:
                return None
        fwd, right, e_sheet = num("touchdown_fwd_cm"), num("touchdown_right_cm"), num("touchdown_err_cm")
        e_max = num("touchdown_err_max_cm")          # coarse sheets: "under about X" -> upper bound only
        row["touchdown_fwd_m"], row["touchdown_right_m"] = fwd, right
        row["touchdown_err_is_upper_bound"] = False
        if fwd is not None and right is not None:
            e = round(math.hypot(fwd, right), 4)
            if e_sheet is not None:
                row["touchdown_err_sheet_mismatch_cm"] = round(100 * (e_sheet - e), 1)
        elif e_sheet is not None:
            e = e_sheet
        else:
            e = e_max
            row["touchdown_err_is_upper_bound"] = e_max is not None
        td = str(s.get("touchdown", "")).strip().lower() in ("yes", "y", "true", "1")
        row["touchdown_err_m"] = e
        row["success_10cm"] = bool(td and e is not None and e <= 0.10) if e is not None else None
        row["success_30cm"] = bool(td and e is not None and e <= 0.30) if e is not None else None
        if d.name not in sheet:
            row["note"] = "no data-sheet row"
        rows.append(row)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    if rows:
        with open(out / "field_runs.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
            w.writeheader()
            w.writerows(rows)
    cmd = [r for r in rows if r["mode"] == "command" and r["touchdown_err_m"] is not None]
    e = [r["touchdown_err_m"] for r in cmd]
    summ = {"label": a.label, "n_runs": len(rows), "n_command_with_tape": len(cmd),
            "n_observe": sum(r["mode"] == "observe" for r in rows),
            "n_pilot_override": sum(bool(r["pilot_override"]) for r in rows),
            "succ10": sum(bool(r["success_10cm"]) for r in cmd), "succ30": sum(bool(r["success_30cm"]) for r in cmd),
            "td_err_median_m": round(float(np.median(e)), 4) if e else None,
            "td_err_max_m": round(float(np.max(e)), 4) if e else None}
    (out / "summary.json").write_text(json.dumps(summ, indent=1))
    print(json.dumps(summ, indent=1))


if __name__ == "__main__":
    main()
