#!/usr/bin/env python3
"""Paired batch of HiMAT SITL runs (label ArduPilot-SITL), one run at a time, headless.

  scripts/run_batch.py --name m3_g0g1 --seeds-file scripts/seeds/m3_seeds.txt \
      --config src/himat_control/config/hard_switch.yaml --config src/himat_control/config/perception_aware.yaml \
      --gps-level G0 --gps-level G1 --set spawn.offset_max_m=1.0 --set spawn.yaw_max_deg=15

Pairing: every (config, gps level) gets the SAME seed list; the seed sets the world (start offset,
yaw) and the GPS error sequence (derived from seed + level), so method comparisons are paired.
Order: seed -> gps level -> config (paired runs are adjacent in time).
Resumable: a (config, level, seed) with a completed summary is skipped.
Writes only under data/batches/<name>/ (git-ignored) so runs never see a dirty tree; processed
results are produced afterwards by analysis scripts.
"""
from __future__ import annotations

import argparse
import csv
import json
import subprocess
import sys
import time
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]

KEYS = ["success", "final_state", "touchdown_err_m", "land_entry_err_m", "land_entry_height_m",
        "final_segment_drift_m", "time_to_land_from_core_s", "handoff_camera", "first_landing_obs_dist_m",
        "setpoint_jump_m", "max_target_step_m_handoff", "max_target_rate_mps_handoff", "handoff_innovation_m",
        "handoff_n_accepted", "handoff_n_rejected", "handoff_gate_to_blend_s", "covis_window_s",
        "mode_switch_delay_s", "n_lost_landing", "ekf_drift_since_core_m_median", "ekf_drift_since_core_m_max",
        "gps_err_injected_rms_m", "pred_tf_err_m_median_in_approach", "pred_enu_err_m_median_in_approach",
        "err_at_h_land_m", "drift_h_land_to_touchdown_m", "touchdown_detected", "success_10cm", "success_30cm",
        "ext_nav_switched", "ext_nav_freeze_after_core_s", "ext_nav_switch_after_core_s", "gps_free_frac_of_core"]


def flatten(s):
    m = s["metrics"]
    row = {"label": s["label"], "run_id": s["run_id"], "variant": s["variant"], "gps_tag": s.get("gps_tag"),
           "gps_level": s["gps_level"], "seed": s["seed"], "status": s["status"], "wall_s": s["wall_s"],
           "sim_s": s["sim_s"], "git_commit": s["git_commit"][:10], "git_dirty": s["git_dirty"],
           "world_config_sha256": s["world_config_sha256"][:16],
           "controller_config_sha256": s["controller_config_sha256"][:16],
           "spawn_dx": s["spawn_random"]["dx"], "spawn_dy": s["spawn_random"]["dy"],
           "spawn_dyaw_deg": s["spawn_random"]["dyaw_deg"], "path": "|".join(m.get("state_path", [])),
           "t_lost_landing_s": m.get("time_in_state_s", {}).get("LOST_LANDING", 0.0),
           "handoff_events": "|".join(m.get("handoff_events", [])),
           "survey_err_m": (s.get("survey") or {}).get("survey_err_m"),
           "n_backoff": m.get("state_path", []).count("BACKOFF"),
           "overrides": " ".join(s.get("overrides", []))}
    det = m.get("detector", {})
    for c in ("down", "front"):
        row[f"det_{c}_processed_frac"] = det.get(c, {}).get("processed_frac")
        row[f"det_{c}_rate_hz"] = det.get(c, {}).get("processed_rate_hz")
        row[f"det_{c}_latency_s_median"] = det.get(c, {}).get("latency_s_median")
    cv = m.get("coverage", {})
    row["covis_pred_in_fov_s"] = (cv.get("covis_pred_in_fov") or {}).get("duration_s")
    row["covis_observed_s"] = (cv.get("covis_observed") or {}).get("duration_s")
    th = cv.get("theta_eff_deg_p5_med_p95_above_2m") or [None, None, None]
    row["theta_eff_p5_deg"], row["theta_eff_med_deg"], row["theta_eff_p95_deg"] = th
    row["coverage_error"] = cv.get("error")
    for k in KEYS:
        row[k] = m.get(k)
    return row


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", required=True)
    ap.add_argument("--config", action="append", required=True)
    ap.add_argument("--gps-level", action="append", default=None)
    ap.add_argument("--gps-sigma-h", type=float, default=None)
    ap.add_argument("--gps-tau", type=float, default=None)
    ap.add_argument("--seeds-file")
    ap.add_argument("--seeds", help="comma-separated, alternative to --seeds-file")
    ap.add_argument("--set", action="append", default=[])
    ap.add_argument("--profile", default="full")
    ap.add_argument("--field-app", action="store_true", help="ROS-free field app instead of the ROS controller")
    ap.add_argument("--timeout", type=float, default=300.0)
    ap.add_argument("--max-consecutive-incomplete", type=int, default=4,
                    help="stop the batch (rc 3) after this many consecutive runs that did not complete")
    ap.add_argument("--max-consecutive-no-touchdown", type=int, default=8,
                    help="stop the batch (rc 4) after this many consecutive runs without touchdown")
    args = ap.parse_args()
    seeds = ([int(ln.split("#")[0]) for ln in Path(args.seeds_file).read_text().splitlines()
              if ln.split("#")[0].strip()]
             if args.seeds_file else [int(x) for x in args.seeds.split(",")])
    levels = args.gps_level or ["G0"]
    out = REPO / "data" / "batches" / args.name
    runs_dir = out / "runs"
    runs_dir.mkdir(parents=True, exist_ok=True)
    git = subprocess.run(["git", "-C", str(REPO), "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
    dirty = bool(subprocess.run(["git", "-C", str(REPO), "status", "--porcelain"], capture_output=True,
                                text=True).stdout.strip())
    meta = {"label": "ArduPilot-SITL", "name": args.name, "configs": args.config, "gps_levels": levels,
            "gps_sigma_h": args.gps_sigma_h, "gps_tau": args.gps_tau, "seeds": seeds, "overrides": args.set,
            "profile": args.profile, "git_commit_at_start": git, "git_dirty_at_start": dirty,
            "started": time.strftime("%Y-%m-%d %H:%M:%S")}
    (out / "batch_meta.json").write_text(json.dumps(meta, indent=1))
    variants = {c: yaml.safe_load(open(c)).get("variant", Path(c).stem) for c in args.config}
    done = {}
    for f in runs_dir.glob("*/summary.json"):
        s = json.loads(f.read_text())
        if s.get("status") == "completed":
            done[(s["variant"], s.get("gps_tag", s["gps_level"]), s["seed"])] = s
    n_total = len(seeds) * len(levels) * len(args.config)
    i = 0
    incomplete = no_td = 0
    t_batch = time.time()
    for seed in seeds:
        for lv in levels:
            gtag = lv + ("" if args.gps_sigma_h is None else f"s{args.gps_sigma_h:g}") + \
                ("" if args.gps_tau is None else f"t{args.gps_tau:g}")
            for c in args.config:
                i += 1
                key = (variants[c], gtag, seed)
                if key in done:
                    continue
                cmd = [sys.executable, str(REPO / "scripts/run_once.py"), "--config", c, "--seed", str(seed),
                       "--gps-level", lv, "--profile", args.profile, "--out", str(runs_dir),
                       "--timeout", str(args.timeout)] + (["--field-app"] if args.field_app else [])
                if args.gps_sigma_h is not None:
                    cmd += ["--gps-sigma-h", str(args.gps_sigma_h)]
                if args.gps_tau is not None:
                    cmd += ["--gps-tau", str(args.gps_tau)]
                for s in args.set:
                    cmd += ["--set", s]
                t0 = time.time()
                r = subprocess.run(cmd, capture_output=True, text=True)
                print(f"[{i}/{n_total}] {key} rc={r.returncode} {time.time() - t0:.0f}s "
                      f"(batch {time.time() - t_batch:.0f}s)", flush=True)
                vtag = variants[c] + ("_fieldapp" if args.field_app else "")
                last = sorted(runs_dir.glob(f"{vtag}_{gtag}_s{seed:04d}_*/summary.json"))
                sm = json.loads(last[-1].read_text()) if last else {"status": "no_summary", "metrics": {}}
                incomplete = incomplete + 1 if sm.get("status") != "completed" else 0
                no_td = no_td + 1 if not sm.get("metrics", {}).get("touchdown_detected") else 0
                if incomplete >= args.max_consecutive_incomplete or no_td >= args.max_consecutive_no_touchdown:
                    why = (f"{incomplete} consecutive incomplete runs" if incomplete >= args.max_consecutive_incomplete
                           else f"{no_td} consecutive runs without touchdown")
                    (out / "STOPPED.txt").write_text(f"{time.strftime('%Y-%m-%d %H:%M:%S')} stopped: {why}; last "
                                                     f"run {key}, status {sm.get('status')}, rc {r.returncode}\n"
                                                     f"stderr tail:\n{r.stderr[-2000:]}\n")
                    print(f"STOPPING batch: {why}", flush=True)
                    write_csv(out, runs_dir)
                    sys.exit(3 if incomplete >= args.max_consecutive_incomplete else 4)
    n = write_csv(out, runs_dir)
    print(f"BATCH {args.name}: {n} runs -> {out / 'batch.csv'}")


def write_csv(out, runs_dir):
    rows = [flatten(json.loads(f.read_text())) for f in sorted(runs_dir.glob("*/summary.json"))]
    if not rows:
        return 0
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(out / "batch.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)
    return len(rows)


if __name__ == "__main__":
    main()
