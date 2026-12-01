#!/usr/bin/env python3
"""One HiMAT landing run in simulation (label ArduPilot-SITL) with ground-truth metrics.

  scripts/run_once.py --config src/himat_control/config/hard_switch.yaml --seed 1 \
      [--set spawn.offset_max_m=1.0 --set spawn.yaw_max_deg=10] [--gps-level ideal]

Generates a seeded world, launches the sim stack with the controller, records /himat/state,
/himat/events, /himat/tags, camera frame counts, MAVROS state and Gazebo ground truth, then computes
metrics from ground truth (the controller never sees it). Raw: data/runs/<run_id>/ (git-ignored).
"""
from __future__ import annotations

import argparse
import bisect
import csv
import datetime as dt
import hashlib
import json
import math
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "scripts"))
sys.path.insert(0, str(REPO / "sim"))
import simproc  # noqa: E402
from himat_sim.touchdown import TouchdownDetector  # noqa: E402

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import QoSProfile, DurabilityPolicy  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from sensor_msgs.msg import CameraInfo  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from mavros_msgs.msg import State  # noqa: E402
from geometry_msgs.msg import Vector3Stamped  # noqa: E402
from himat_msgs.msg import HimatState, TagObservationArray  # noqa: E402
from apriltag_msgs.msg import AprilTagDetectionArray  # noqa: E402

LABEL = "ArduPilot-SITL"


def st(s):
    return s.sec + 1e-9 * s.nanosec


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


class Recorder(Node):
    def __init__(self):
        super().__init__("himat_recorder", parameter_overrides=[
            rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)])
        self.states, self.events, self.obs, self.gt, self.fcu, self.gps_err = [], [], [], [], [], []
        self.frames = {"down": [], "front": []}
        # every apriltag_ros output message (one per PROCESSED frame, empty if nothing detected):
        # (image stamp, receipt sim time, [(id, decision_margin, corners)])
        self.dets = {"down": [], "front": []}
        for c in self.dets:
            self.create_subscription(AprilTagDetectionArray, f"/himat/{c}/detections",
                                     lambda m, c=c: self.dets[c].append(
                                         (st(m.header.stamp), self.get_clock().now().nanoseconds * 1e-9,
                                          [(d.id, float(d.decision_margin), [[k.x, k.y] for k in d.corners])
                                           for d in m.detections])), 50)
        self.create_subscription(HimatState, "/himat/state", self._state, 50)
        self.create_subscription(String, "/himat/events", lambda m: self.events.append(json.loads(m.data)),
                                 QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(TagObservationArray, "/himat/tags", self._tags, 50)
        self.create_subscription(Odometry, "/himat/ground_truth/odom", self._gt, 100)
        self.create_subscription(State, "/mavros/state", self._fcu, 10)
        self.create_subscription(Vector3Stamped, "/himat/sim/gps_error", lambda m: self.gps_err.append(
            (st(m.header.stamp), m.vector.x, m.vector.y, m.vector.z)), 20)
        for c in self.frames:
            self.create_subscription(CameraInfo, f"/himat/{c}/camera_info",
                                     lambda m, c=c: self.frames[c].append(st(m.header.stamp)), 50)

    def _state(self, m):
        self.states.append({"t": st(m.header.stamp), "state": m.state,
                            "x": m.vehicle_local.x, "y": m.vehicle_local.y, "z": m.vehicle_local.z,
                            "tx": m.target_local.x, "ty": m.target_local.y, "tz": m.target_local.z,
                            "vx": m.cmd_vel.x, "vy": m.cmd_vel.y, "vz": m.cmd_vel.z,
                            "pred_tf_valid": m.pred_tagframe_valid, "pred_tf_x": m.pred_tagframe.x,
                            "pred_tf_y": m.pred_tagframe.y, "pred_enu_valid": m.pred_enu_valid,
                            "pred_enu_x": m.pred_enu.x, "pred_enu_y": m.pred_enu.y,
                            "landing_valid": m.landing_valid, "land_x": m.landing_est.x, "land_y": m.landing_est.y,
                            "h": m.height_above_tag, "err_est": m.horiz_err_est,
                            "g_age": m.guidance_age_s, "l_age": m.landing_age_s})

    def _tags(self, m):
        for o in m.observations:
            self.obs.append({"t": st(o.header.stamp), "camera": o.camera, "tag_id": o.tag_id,
                             "range_m": o.range_m, "view_deg": o.view_angle_deg, "pixel_size": o.pixel_size,
                             "x": o.p_local.x, "y": o.p_local.y, "z": o.p_local.z})

    def _gt(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.gt.append((st(m.header.stamp), p.x, p.y, p.z, q.x, q.y, q.z, q.w))

    def _fcu(self, m):
        if not self.fcu or self.fcu[-1][1:] != (m.mode, m.armed):
            self.fcu.append((self.get_clock().now().nanoseconds * 1e-9, m.mode, m.armed))


def gt_at(gt, t):
    ts = [g[0] for g in gt]
    i = bisect.bisect_left(ts, t)
    i = min(max(i, 0), len(gt) - 1)
    return np.array(gt[i][1:])


def write_csv(path, rows):
    if not rows:
        Path(path).write_text("")
        return
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)


def metrics(rec: Recorder, man: dict, td_cfg: dict, h_land: float = 0.8) -> dict:
    tags_w = {t["id"]: np.array(t["pose"][:2]) for t in man["derived"]["tags"]}
    land_id = next(t["id"] for t in man["derived"]["tags"] if t["role"] == "landing")
    guid_id = next(t["id"] for t in man["derived"]["tags"] if t["role"] == "guidance")
    p_land = tags_w[land_id]
    ev = rec.events
    t_core = next((e["t"] for e in ev if e.get("event") == "phase" and e.get("phase") == "CORE"), None)
    trans = [e for e in ev if e.get("event") == "transition"]
    path = [e["to"] for e in trans]
    m = {"state_path": path, "final_state": path[-1] if path else None}
    # touchdown from ground truth
    td = TouchdownDetector.from_config(td_cfg)
    hit = None
    for g in rec.gt:
        hit = td.update(g[0], g[1], g[2], g[3]) or hit
    if hit:
        m["touchdown_t"] = hit["t"]
        m["touchdown_err_m"] = float(np.linalg.norm(np.array([hit["x"], hit["y"]]) - p_land))
        m["touchdown_err_xy_m"] = (np.array([hit["x"], hit["y"]]) - p_land).round(4).tolist()
    # LAND entry (controller hands over to ArduPilot LAND)
    le = next((e for e in ev if e.get("event") == "mode_request"), None)
    if le:
        g = gt_at(rec.gt, le["t"])
        m["land_entry_t"] = le["t"]
        m["land_entry_mode"] = le["mode"]
        m["land_entry_err_m"] = float(np.linalg.norm(g[:2] - p_land))
        m["land_entry_height_m"] = float(g[2])
        if hit:
            m["final_segment_drift_m"] = float(np.linalg.norm(np.array([hit["x"], hit["y"]]) - g[:2]))
    if t_core is not None and hit:
        m["time_to_land_from_core_s"] = hit["t"] - t_core
    # detections
    det = {}
    for o in rec.obs:
        k = f"{o['camera']}/tag{o['tag_id']}"
        d = det.setdefault(k, {"n": 0, "first_t": o["t"], "first_range_m": o["range_m"]})
        d["n"] += 1
        d["last_t"] = o["t"]
    for k, d in det.items():
        cam = k.split("/")[0]
        nfr = sum(1 for f in rec.frames[cam] if t_core is None or f >= t_core)
        d["frames_in_core"] = nfr
        if t_core is not None:
            d["first_t_from_core_s"] = d["first_t"] - t_core
    m["detections"] = det
    t_g = [o["t"] for o in rec.obs if o["tag_id"] == guid_id]
    t_l = [o["t"] for o in rec.obs if o["tag_id"] == land_id]
    if t_g and t_l:
        m["first_landing_obs_t"] = min(t_l)
        m["covis_window_s"] = max(0.0, max(t_g) - min(t_l))
    ho = next((e for e in ev if e.get("event") == "handoff_done"), None)
    fl = next((e for e in ev if e.get("event") == "first_landing_obs"), None)
    if ho:
        m["handoff_done_t"] = ho["t"]
        m["setpoint_jump_m"] = ho.get("setpoint_jump_m")
        m["handoff_innovation_m"] = ho.get("innovation_m")
        m["handoff_camera"] = fl.get("camera") if fl else None
        if fl:
            m["mode_switch_delay_s"] = ho["t"] - fl["t"]
            g = gt_at(rec.gt, fl["t"])
            m["first_landing_obs_dist_m"] = float(np.linalg.norm(g[:2] - p_land))
            m["first_landing_obs_height_m"] = float(g[2])
    # predictions vs truth at handoff (both b frames), from the state log, in local frame
    # (local->world offset from GT vs MAVROS vehicle position, median over the run)
    if rec.states:
        offs = []
        for s in rec.states[::10]:
            g = gt_at(rec.gt, s["t"])
            offs.append(g[:2] - np.array([s["x"], s["y"]]))
        o = np.median(np.array(offs), axis=0)
        m["local_to_world_offset_m"] = o.round(4).tolist()
        for key in ("tf", "enu"):
            errs = [float(np.linalg.norm(np.array([s[f"pred_{key}_x"], s[f"pred_{key}_y"]]) + o - p_land))
                    for s in rec.states if s[f"pred_{key}_valid"] and s["state"] in ("APPROACH", "HANDOFF")]
            if errs:
                m[f"pred_{key}_err_m_median_in_approach"] = float(np.median(errs))
                m[f"pred_{key}_err_m_last_in_approach"] = errs[-1]
    # time spent in each controller state (from transitions; last state until touchdown/end)
    tt = [(e["t"], e["to"]) for e in trans]
    t_stop = hit["t"] if hit else (rec.gt[-1][0] if rec.gt else None)
    dur = {}
    for (ta, sa), (tb, _) in zip(tt, tt[1:] + [(t_stop, None)]):
        if tb is not None and sa != "DONE":
            dur[sa] = dur.get(sa, 0.0) + max(0.0, tb - ta)   # LAND lasts until touchdown
    m["time_in_state_s"] = {k: round(v, 3) for k, v in dur.items()}
    m["n_lost_landing"] = path.count("LOST_LANDING")
    # handoff smoothness: largest per-cycle target step and target rate from 1 s before the first
    # landing observation to 1 s after handoff_done
    if ho and fl and rec.states:
        w = [s for s in rec.states if fl["t"] - 1.0 <= s["t"] <= ho["t"] + 1.0]
        steps, rates = [], []
        for a, b in zip(w, w[1:]):
            d = math.hypot(b["tx"] - a["tx"], b["ty"] - a["ty"])
            steps.append(d)
            if b["t"] > a["t"]:
                rates.append(d / (b["t"] - a["t"]))
        if steps:
            m["max_target_step_m_handoff"] = max(steps)
            m["max_target_rate_mps_handoff"] = max(rates) if rates else None
        for k in ("n_accepted", "n_rejected", "gate_d_last", "inconsistent", "gate_to_blend_s"):
            if k in ho:
                m[f"handoff_{k}"] = ho[k]
    m["handoff_events"] = [e["event"] for e in ev if e.get("event") in
                           ("blend_start", "handoff_inconsistent", "handoff_timeout")]
    # EKF horizontal drift vs ground truth (offset change since CORE start) and injected GPS error
    if rec.states and t_core is not None:
        o0 = None
        drift = []
        for s in rec.states:
            g = gt_at(rec.gt, s["t"])
            o = g[:2] - np.array([s["x"], s["y"]])
            if o0 is None and s["t"] >= t_core:
                o0 = o
            if o0 is not None:
                drift.append(float(np.linalg.norm(o - o0)))
        if drift:
            m["ekf_drift_since_core_m_median"] = float(np.median(drift))
            m["ekf_drift_since_core_m_max"] = float(np.max(drift))
    if rec.gps_err:
        ge = np.array([[g[1], g[2]] for g in rec.gps_err])
        m["gps_err_injected_rms_m"] = float(np.sqrt(np.mean(np.sum(ge ** 2, axis=1))))
        m["gps_err_injected_max_m"] = float(np.max(np.linalg.norm(ge, axis=1)))
        m["gps_glitch_frac"] = float(np.mean([g[3] for g in rec.gps_err]))
    # horizontal error when the vehicle (ground truth) first descends through h_land, for every method
    # h_land: same for every method (controller config params.h_land; 0.4 until 2026-11-29)
    m["h_land_m"] = h_land
    t_core2 = t_core if t_core is not None else -1e9
    for g in rec.gt:
        if g[0] > t_core2 and g[3] <= h_land and m.get("land_entry_t") is not None and g[0] >= m["land_entry_t"] - 5:
            m["err_at_h_land_m"] = float(np.linalg.norm(np.array(g[1:3]) - p_land))
            m["t_at_h_land"] = g[0]
            break
    if hit and "err_at_h_land_m" in m:
        m["drift_h_land_to_touchdown_m"] = float(np.linalg.norm(
            np.array([hit["x"], hit["y"]]) - np.array(next(g[1:3] for g in rec.gt if g[0] == m["t_at_h_land"]))))
    m["success"] = bool(hit) and m.get("final_state") in ("LAND", "DONE") and "ABORT" not in path
    m["touchdown_detected"] = bool(hit)
    # success thresholds fixed from physical meaning (decision 2026-11-27)
    m["success_10cm"] = bool(hit) and m["touchdown_err_m"] <= 0.10
    m["success_30cm"] = bool(hit) and m["touchdown_err_m"] <= 0.30
    # M6 GPS-free: when the tag map froze, when the EKF switched to external nav, and what fraction of the
    # core mission (to touchdown) ran without GPS
    fz = next((e for e in ev if e.get("event") == "ext_nav_map_frozen"), None)
    sw = next((e for e in ev if e.get("event") == "ext_nav_source_switch" and e.get("success")), None)
    m["ext_nav_switched"] = bool(sw)
    if fz and t_core is not None:
        m["ext_nav_freeze_after_core_s"] = round(fz["t"] - t_core, 3)
    if sw and t_core is not None:
        m["ext_nav_switch_after_core_s"] = round(sw["t"] - t_core, 3)
        if hit:
            m["gps_free_frac_of_core"] = round((hit["t"] - sw["t"]) / max(hit["t"] - t_core, 1e-6), 4)
    m["detector"] = detector_stats(rec, t_core, m.get("touchdown_t"))
    return m


def detector_stats(rec, t0, t1):
    """Achieved detection rate per camera between CORE start and touchdown: frames published vs frames
    processed by apriltag_ros (one output message per processed frame), latency = receipt - image stamp."""
    out = {}
    for c in rec.frames:
        lo = t0 if t0 is not None else -1e18
        hi = t1 if t1 is not None else 1e18
        fr = [f for f in rec.frames[c] if lo <= f <= hi]
        dd = [d for d in rec.dets[c] if lo <= d[0] <= hi]
        lat = [d[1] - d[0] for d in dd]
        span = (fr[-1] - fr[0]) if len(fr) > 1 else 0.0
        out[c] = {"frames": len(fr), "processed": len(dd),
                  "processed_frac": round(len(dd) / len(fr), 4) if fr else None,
                  "frame_rate_hz": round((len(fr) - 1) / span, 2) if span > 0 else None,
                  "processed_rate_hz": round(len(dd) / span, 2) if span > 0 else None,
                  "latency_s_median": round(float(np.median(lat)), 4) if lat else None,
                  "latency_s_p95": round(float(np.percentile(lat, 95)), 4) if lat else None}
    return out


def sitl_origin(man):
    """GPS lat/lon of the Gazebo world origin. Measured (2026-11-27, PLND-A G0 run, pre-takeoff GPS vs ground
    truth): it equals the world file's spherical_coordinates to within 4-7 cm (their 6-decimal precision),
    not the sim_vehicle CMAC location (0.68 m away)."""
    sc = man["config"]["world"]["spherical_coordinates"]
    return float(sc["lat_deg"]), float(sc["lon_deg"])


def make_survey(man, args, path):
    """GPS-surveyed landing-tag position for baseline A: true position + survey error drawn from the same
    G-process (stationary marginal N(0, sigma_h^2) per axis; independent 'survey' seed stream; no glitch)."""
    sys.path.insert(0, str(REPO / "src/himat_simtools"))
    from himat_simtools.gps_model import derive_seed, metres_to_deg
    levels = yaml.safe_load((REPO / "src/himat_simtools/config/gps_levels.yaml").read_text())
    sigma = levels[args.gps_level]["sigma_h"] if args.gps_level in levels else 0.0
    if args.gps_sigma_h is not None:
        sigma = args.gps_sigma_h
    rng = np.random.default_rng(derive_seed(args.seed, args.gps_level, "survey"))
    e = rng.normal(0.0, sigma, 2) if sigma > 0 else np.zeros(2)          # [east, north]
    land = next(t for t in man["derived"]["tags"] if t["role"] == "landing")
    lat0, lon0 = sitl_origin(man)
    dlat, dlon = metres_to_deg(land["pose"][1] + e[1], land["pose"][0] + e[0], lat0)
    s = {"lat_deg": lat0 + dlat, "lon_deg": lon0 + dlon, "survey_err_en_m": e.tolist(), "sigma_h": sigma,
         "note": "simulated survey (world spherical_coordinates origin); not a real site"}
    Path(path).write_text(yaml.safe_dump(s))
    return {"survey_err_en_m": [round(float(x), 4) for x in e], "survey_err_m": float(np.linalg.norm(e)),
            "sigma_h": sigma}


class FieldAppEvents:
    """Tails the field app's events.jsonl. The app's core runs on time.monotonic(); each line carries t_app and
    t_sim (sim time at emission, from gz /clock), so event times are mapped to sim time: t += t_sim - t_app."""

    def __init__(self, path):
        self.path, self.pos = Path(path), 0

    def poll(self):
        if not self.path.exists():
            return []
        out = []
        with open(self.path) as f:
            f.seek(self.pos)
            for line in f:
                if not line.endswith("\n"):
                    break
                self.pos += len(line)
                e = json.loads(line)
                if "t_sim" in e and "t_app" in e:
                    off = e["t_sim"] - e["t_app"]
                    if "t" in e and isinstance(e["t"], (int, float)):
                        e["t_app_clock"] = e["t"]
                        e["t"] = e["t"] + off
                out.append(e)
        return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=str(REPO / "src/himat_control/config/hard_switch.yaml"))
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--set", action="append", default=[])
    ap.add_argument("--profile", default="full")
    ap.add_argument("--gps-level", default="G0", help="G0 (ideal) | G1 (measured) | G2 (degraded)")
    ap.add_argument("--gps-sigma-h", type=float, default=None, help="override sigma_h [m] (sweeps)")
    ap.add_argument("--gps-tau", type=float, default=None, help="override tau [s] (sweeps)")
    ap.add_argument("--timeout", type=float, default=300.0, help="wall-clock limit [s]")
    ap.add_argument("--out", default=str(REPO / "data" / "runs"))
    ap.add_argument("--field-app", action="store_true",
                    help="run the ROS-free field app (field/himat_field/app.py) instead of MAVROS + ROS controller")
    ap.add_argument("--field-app-shadow", action="store_true",
                    help="ROS stack flies; the field app observes the same images in OBSERVE mode (per-frame comparison)")
    args = ap.parse_args()
    cfg = yaml.safe_load(open(args.config))
    variant = cfg.get("variant", Path(args.config).stem)
    ts = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    gtag = args.gps_level + ("" if args.gps_sigma_h is None else f"s{args.gps_sigma_h:g}") + \
        ("" if args.gps_tau is None else f"t{args.gps_tau:g}")
    run_id = f"{variant}{'_fieldapp' if args.field_app else ''}{'_shadow' if args.field_app_shadow else ''}_{gtag}_s{args.seed:04d}_{ts}"
    run_dir = Path(args.out) / run_id
    run_dir.mkdir(parents=True)
    wname = f"run_{variant}_s{args.seed:04d}"
    subprocess.check_call([sys.executable, str(REPO / "scripts/gen_world.py"), "--quiet", "--name", wname,
                           "--profile", args.profile, "--set", f"spawn.seed={args.seed}", *sum([["--set", s] for s in args.set], [])])
    wdir = REPO / "sim" / "generated" / wname
    man = yaml.safe_load((wdir / "manifest.yaml").read_text())
    meta = {"label": LABEL, "run_id": run_id, "variant": variant, "field_app": bool(args.field_app), "field_app_shadow": bool(args.field_app_shadow), "seed": args.seed, "gps_level": args.gps_level,
            "gps_tag": gtag, "gps_sigma_h_override": args.gps_sigma_h, "gps_tau_override": args.gps_tau,
            "overrides": args.set, "profile": args.profile, "world_config_sha256": man["config_sha256"],
            "world_files_sha256": man["files_sha256"], "git_commit": man["git_commit"], "git_dirty": man["git_dirty"],
            "controller_config": str(Path(args.config).resolve().relative_to(REPO)),
            "controller_config_sha256": sha(args.config), "spawn_pose": man["derived"]["spawn_pose"],
            "spawn_random": man["derived"]["spawn_random"]}
    survey_path = None
    if cfg.get("mission") == "plnd_a" or cfg.get("needs_survey"):
        survey_path = run_dir / "survey.yaml"
        meta["survey"] = make_survey(man, args, survey_path)
    leftovers = simproc.kill_leftovers()
    procs = simproc.Procs(run_dir / "logs")
    rclpy.init()
    rec = Recorder()
    t0 = time.time()
    status = "timeout"
    try:
        simproc.sim_stack(procs, wdir, run_dir, controller_config=args.config, gps_level=args.gps_level,
                          gps_seed=args.seed, gps_sigma_h=args.gps_sigma_h, gps_tau=args.gps_tau,
                          survey_yaml=survey_path, gz_seed=args.seed, field_app=args.field_app,
                          field_app_shadow=args.field_app_shadow)
        app_ev = FieldAppEvents(run_dir / "field_app" / "events.jsonl") if args.field_app else None
        while time.time() - t0 < args.timeout:
            rclpy.spin_once(rec, timeout_sec=0.05)
            if app_ev is not None:
                rec.events += app_ev.poll()
            if any(e.get("event") in ("disarmed", "takeoff_timeout") for e in rec.events):
                status = "completed"
                t_end = time.time() + 3.0          # a few more seconds of ground truth
                while time.time() < t_end:
                    rclpy.spin_once(rec, timeout_sec=0.05)
                break
    finally:
        procs.stop()
        left_after = simproc.kill_leftovers()
    wall = time.time() - t0
    m = metrics(rec, man, man["config"]["touchdown"], h_land=float(cfg.get("params", {}).get("h_land", 0.8)))
    try:                                         # eval-only coverage logger (ground truth only)
        import coverage as cov
        t_core = next((e["t"] for e in rec.events if e.get("event") == "phase" and e.get("phase") == "CORE"), None)
        m["coverage"] = cov.compute(run_dir, wdir, rec.gt, rec.frames, rec.dets, t_core, m.get("touchdown_t"))
    except Exception as ex:                      # never lose a run because of the logger
        m["coverage"] = {"error": repr(ex)}
    summary = {**meta, "status": status, "wall_s": round(wall, 1),
               "sim_s": round(rec.gt[-1][0] - rec.gt[0][0], 1) if rec.gt else None,
               "leftovers_killed_before": leftovers, "leftovers_after": left_after, "metrics": m}
    write_csv(run_dir / "state.csv", rec.states)
    write_csv(run_dir / "tags.csv", rec.obs)
    write_csv(run_dir / "gt.csv", [{"t": g[0], "x": g[1], "y": g[2], "z": g[3], "qx": g[4], "qy": g[5],
                                    "qz": g[6], "qw": g[7]} for g in rec.gt])
    (run_dir / "detections.json").write_text(json.dumps(rec.dets))
    write_csv(run_dir / "frames.csv", [{"camera": c, "t": f} for c in rec.frames for f in rec.frames[c]])
    (run_dir / "events.json").write_text(json.dumps(rec.events, indent=1))
    (run_dir / "fcu_modes.json").write_text(json.dumps(rec.fcu))
    write_csv(run_dir / "gps_error.csv", [{"t": g[0], "e": g[1], "n": g[2], "glitch": g[3]} for g in rec.gps_err])
    (run_dir / "summary.json").write_text(json.dumps(summary, indent=1, default=float))
    print(json.dumps({k: v for k, v in summary.items() if k not in ("world_files_sha256",)}, indent=1, default=float))
    rec.destroy_node()
    rclpy.try_shutdown()
    return 0 if m.get("success") else 1


if __name__ == "__main__":
    sys.exit(main())
