#!/usr/bin/env python3
"""M1 validation: bringup through MAVROS + tag_localizer accuracy against Gazebo ground truth.

SIMULATION ONLY (127.0.0.1). Result label: ArduPilot-SITL.
This is a TEST HARNESS: it uses ground truth to fly a scripted route over the tags (the HiMAT
controller never uses ground truth). Steps:
  1. generate the default world; launch sim_stack (gz, bridge, apriltag x2, SITL, MAVROS, tag_localizer)
  2. via MAVROS only: GUIDED, arm, takeoff to the approach altitude
  3. scripted waypoints (setpoint_raw/local) from the start pose to over the landing tag, varying
     altitude and yaw, then LAND
  4. compare every /himat/tags observation with ground truth at the image stamp:
       body frame : p_body vs R_wb^T (p_tag_w - p_wb)       (perception + extrinsics + time alignment)
       local frame: p_local vs p_tag_w - o                   (adds the EKF/MAVROS pose error)
     where o = median(GT position - MAVROS local position) over the flight.
Pass: for every (camera, tag) with n >= 20, median body-frame error <= 2 % of median range.
Outputs: data/runs/m1_<ts>/ (raw, git-ignored); results/m1/tag_localizer_validation.json (+ binned csv).
"""
from __future__ import annotations

import argparse
import bisect
import csv
import datetime as dt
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
import simproc  # noqa: E402

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from mavros_msgs.msg import PositionTarget, State  # noqa: E402
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode  # noqa: E402
from himat_msgs.msg import TagObservationArray  # noqa: E402

sys.path.insert(0, str(REPO / "src" / "himat_perception"))
from himat_perception.transforms import quat_to_R, slerp  # noqa: E402

LABEL = "ArduPilot-SITL"
MASK_POS_YAW = (PositionTarget.IGNORE_VX | PositionTarget.IGNORE_VY | PositionTarget.IGNORE_VZ |
                PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY | PositionTarget.IGNORE_AFZ |
                PositionTarget.IGNORE_YAW_RATE)


def st(stamp):
    return stamp.sec + 1e-9 * stamp.nanosec


class Harness(Node):
    def __init__(self):
        super().__init__("m1_harness", parameter_overrides=[
            rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)])
        self.state = None
        self.local = []      # (t, p, q)
        self.gt_t, self.gt_p, self.gt_q = [], [], []
        self.obs = []
        self.create_subscription(State, "/mavros/state", lambda m: setattr(self, "state", m), 10)
        self.create_subscription(PoseStamped, "/mavros/local_position/pose", self._local, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/himat/ground_truth/odom", self._gt, 50)
        self.create_subscription(TagObservationArray, "/himat/tags", self._tags, 50)
        self.sp_pub = self.create_publisher(PositionTarget, "/mavros/setpoint_raw/local", 10)
        self.cli_mode = self.create_client(SetMode, "/mavros/set_mode")
        self.cli_arm = self.create_client(CommandBool, "/mavros/cmd/arming")
        self.cli_to = self.create_client(CommandTOL, "/mavros/cmd/takeoff")

    def _local(self, m):
        p, q = m.pose.position, m.pose.orientation
        self.local.append((st(m.header.stamp), np.array([p.x, p.y, p.z]), np.array([q.x, q.y, q.z, q.w])))

    def _gt(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.gt_t.append(st(m.header.stamp))
        self.gt_p.append(np.array([p.x, p.y, p.z]))
        self.gt_q.append(np.array([q.x, q.y, q.z, q.w]))

    def _tags(self, m):
        for o in m.observations:
            self.obs.append(o)

    def gt_at(self, t):
        i = bisect.bisect_right(self.gt_t, t)
        if i == 0 or i >= len(self.gt_t):
            return None
        t0, t1 = self.gt_t[i - 1], self.gt_t[i]
        a = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
        return (1 - a) * self.gt_p[i - 1] + a * self.gt_p[i], slerp(self.gt_q[i - 1], self.gt_q[i], a)

    def call(self, cli, req, timeout=10.0):
        if not cli.wait_for_service(timeout_sec=timeout):
            return None
        fut = cli.call_async(req)
        t0 = time.time()
        while not fut.done() and time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
        return fut.result() if fut.done() else None

    def spin_for(self, s, sp=None):
        t_end = time.time() + s
        next_sp = 0.0
        while time.time() < t_end:
            rclpy.spin_once(self, timeout_sec=0.02)
            if sp is not None and time.time() >= next_sp:
                self.send_sp(*sp)
                next_sp = time.time() + 0.1

    def send_sp(self, x, y, z, yaw):
        m = PositionTarget()
        m.header.stamp = self.get_clock().now().to_msg()
        m.coordinate_frame = PositionTarget.FRAME_LOCAL_NED   # MAVROS converts ENU input -> NED
        m.type_mask = MASK_POS_YAW
        m.position.x, m.position.y, m.position.z = float(x), float(y), float(z)
        m.yaw = float(yaw)
        self.sp_pub.publish(m)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", default="m1")
    ap.add_argument("--profile", default="full")
    ap.add_argument("--results", default="m1", help="results/<dir> for the processed output")
    args = ap.parse_args()
    ts = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    run_dir = REPO / "data" / "runs" / f"m1_{ts}"
    run_dir.mkdir(parents=True)
    subprocess.check_call([sys.executable, str(REPO / "scripts" / "gen_world.py"), "--quiet",
                           "--name", args.name, "--profile", args.profile])
    wdir = REPO / "sim" / "generated" / args.name
    man = yaml.safe_load((wdir / "manifest.yaml").read_text())
    tags_w = {t["id"]: np.array([t["pose"][0], t["pose"][1], t["core_height_m"]]) for t in man["derived"]["tags"]}
    alt = man["config"]["approach"]["altitude_m"]

    n_left = simproc.kill_leftovers()
    procs = simproc.Procs(run_dir / "logs")
    rclpy.init()
    h = Harness()
    res = {"label": LABEL, "world": str(wdir), "profile": args.profile,
           "detector": man["config"].get("detector"),
           "camera_rates_hz": {c: man["config"]["render_profiles"][args.profile][c]["rate_hz"] for c in ("down", "front")}, "manifest_config_sha256": man["config_sha256"],
           "git_commit": man["git_commit"], "leftovers_killed_before": n_left, "events": {}, "checks": {}}
    t_wall0 = time.time()
    try:
        simproc.sim_stack(procs, wdir, run_dir)
        # ---- 1. MAVROS connection + EKF origin
        t0 = time.time()
        while time.time() - t0 < 120 and not (h.state and h.state.connected and h.local):
            h.spin_for(0.5)
        res["checks"]["mavros_connected"] = bool(h.state and h.state.connected)
        res["checks"]["local_position_available"] = bool(h.local)
        res["events"]["connected_wall_s"] = round(time.time() - t_wall0, 1)
        if not (res["checks"]["mavros_connected"] and res["checks"]["local_position_available"]):
            raise RuntimeError("MAVROS not connected or no local position")
        # ---- 2. GUIDED, arm (retry until pre-arm checks pass), takeoff
        armed = False
        t0 = time.time()
        while time.time() - t0 < 180 and not armed:
            h.call(h.cli_mode, SetMode.Request(custom_mode="GUIDED"))
            r = h.call(h.cli_arm, CommandBool.Request(value=True))
            h.spin_for(1.0)
            armed = bool(h.state and h.state.armed)
            if not armed:
                h.spin_for(2.0)
        res["checks"]["armed_via_mavros"] = armed
        res["events"]["armed_wall_s"] = round(time.time() - t_wall0, 1)
        if not armed:
            raise RuntimeError("could not arm via MAVROS")
        r = h.call(h.cli_to, CommandTOL.Request(altitude=float(alt)))
        res["checks"]["takeoff_accepted"] = bool(r and r.success)
        t0 = time.time()
        while time.time() - t0 < 60 and not (h.local and h.local[-1][1][2] >= 0.95 * alt):
            h.spin_for(0.2)
        res["checks"]["takeoff_reached_alt_local"] = bool(h.local and h.local[-1][1][2] >= 0.95 * alt)
        h.spin_for(2.0)
        # world <-> map offset (harness only), from current GT and MAVROS samples
        t_now = h.local[-1][0]
        g = h.gt_at(t_now)
        if g is None:      # MAVROS stamp newer than the last ground-truth sample: vehicle is hovering
            g = (h.gt_p[-1], h.gt_q[-1])
        o = g[0] - h.local[-1][1]
        # ---- 3. scripted route (world ENU -> map), yaw in ENU rad
        north = math.pi / 2
        route = [((0, -10, alt), north, 8), ((0, -6, alt), north, 6), ((0, -3, alt), north, 6),
                 ((0, 0, alt), north, 8), ((0, 0, alt), north + math.radians(35), 6),
                 ((0.4, -0.3, 2.0), north, 6), ((0, 0, 1.2), north - math.radians(25), 6),
                 ((0, 0, 0.8), north, 6)]
        for (xw, yw, z), yaw, dur in route:
            xm, ym = xw - o[0], yw - o[1]
            h.spin_for(dur, sp=(xm, ym, z, yaw))
        res["events"]["route_done_wall_s"] = round(time.time() - t_wall0, 1)
        h.call(h.cli_mode, SetMode.Request(custom_mode="LAND"))
        t0 = time.time()
        while time.time() - t0 < 60 and h.state.armed:
            h.spin_for(0.5)
        res["checks"]["landed_disarmed"] = not h.state.armed
    finally:
        h_obs = list(h.obs)
        procs.stop()
        res["leftovers_after_stop"] = simproc.kill_leftovers()
    res["wall_s_total"] = round(time.time() - t_wall0, 1)

    # ---- 4. evaluation
    # time alignment of MAVROS local pose vs GT: lag that minimises |local + o - GT|
    L = h.local
    lags = np.arange(-0.2, 0.2001, 0.01)
    errs = []
    for lag in lags:
        e = []
        for (t, p, q) in L[::5]:
            g = h.gt_at(t + lag)
            if g is not None:
                e.append(g[0] - p)
        e = np.array(e)
        errs.append(np.median(np.linalg.norm(e - np.median(e, axis=0), axis=1)))
    best = float(lags[int(np.argmin(errs))])
    diffs = np.array([h.gt_at(t)[0] - p for (t, p, q) in L if h.gt_at(t) is not None])
    o_med = np.median(diffs, axis=0)
    res["mavros_vs_gt"] = {"origin_offset_world_minus_map_m": o_med.round(4).tolist(),
                           "local_pos_err_median_m": round(float(np.median(np.linalg.norm(diffs - o_med, axis=1))), 4),
                           "local_pos_err_p95_m": round(float(np.percentile(np.linalg.norm(diffs - o_med, axis=1), 95)), 4),
                           "best_time_lag_s": best,
                           "note": "lag > 0: MAVROS stamps are earlier than ground truth by this amount"}
    rows = []
    for ob in h_obs:
        t = st(ob.header.stamp)
        g = h.gt_at(t)
        if g is None or ob.tag_id not in tags_w:
            continue
        p_wb, q_wb = g
        R_wb = quat_to_R(q_wb)
        pt = tags_w[ob.tag_id]
        body_true = R_wb.T @ (pt - p_wb)
        body_est = np.array([ob.p_body.x, ob.p_body.y, ob.p_body.z])
        loc_true = pt - o_med
        loc_est = np.array([ob.p_local.x, ob.p_local.y, ob.p_local.z])
        rows.append({"t": round(t, 3), "camera": ob.camera, "tag_id": ob.tag_id,
                     "range_m": round(ob.range_m, 3), "view_deg": round(ob.view_angle_deg, 2),
                     "pixel_size": round(ob.pixel_size, 1), "margin": round(ob.decision_margin, 1),
                     "pose_dt_s": round(ob.pose_dt_s, 4), "pose_extrap": ob.pose_extrapolated,
                     "body_err_m": round(float(np.linalg.norm(body_est - body_true)), 4),
                     "body_err_xyz": (body_est - body_true).round(4).tolist(),
                     "local_err_m": round(float(np.linalg.norm(loc_est - loc_true)), 4),
                     "local_err_xy_m": round(float(np.linalg.norm((loc_est - loc_true)[:2])), 4)})
    with open(run_dir / "tag_obs.csv", "w", newline="") as f:
        if rows:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
    groups = {}
    for r in rows:
        groups.setdefault(f"{r['camera']}/tag{r['tag_id']}", []).append(r)
    res["per_camera_tag"] = {}
    for k, g in sorted(groups.items()):
        be = np.array([r["body_err_m"] for r in g]); le = np.array([r["local_err_m"] for r in g])
        rg = np.array([r["range_m"] for r in g])
        res["per_camera_tag"][k] = {
            "n": len(g), "range_m_min_med_max": [round(float(rg.min()), 2), round(float(np.median(rg)), 2),
                                                  round(float(rg.max()), 2)],
            "body_err_m_median": round(float(np.median(be)), 4), "body_err_m_p95": round(float(np.percentile(be, 95)), 4),
            "body_err_pct_range_median": round(float(np.median(be / rg) * 100), 2),
            "local_err_m_median": round(float(np.median(le)), 4), "local_err_m_p95": round(float(np.percentile(le, 95)), 4),
            "pose_extrapolated_frac": round(float(np.mean([r["pose_extrap"] for r in g])), 3),
            "pose_dt_s_median_abs": round(float(np.median([abs(r["pose_dt_s"]) for r in g])), 4)}
        if len(g) >= 20:
            res["checks"][f"body_err_{k}_le_2pct"] = res["per_camera_tag"][k]["body_err_pct_range_median"] <= 2.0
    res["checks"]["observations_received"] = len(rows) > 0
    res["checks"]["clean_teardown"] = res["leftovers_after_stop"] == 0
    res["pass"] = all(res["checks"].values())
    (run_dir / "summary.json").write_text(json.dumps(res, indent=1))
    out = REPO / "results" / args.results
    out.mkdir(parents=True, exist_ok=True)
    res_pub = dict(res, raw_run_dir=str(run_dir.relative_to(REPO)), script="scripts/m1_validate.py")
    (out / "tag_localizer_validation.json").write_text(json.dumps(res_pub, indent=1))
    # binned body error by camera/tag and range (processed data, committed)
    with open(out / "tag_localizer_error_by_range.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["label", "camera", "tag_id", "range_lo_m", "range_hi_m", "n", "body_err_median_m",
                    "body_err_p95_m", "view_deg_median"])
        for k, g in sorted(groups.items()):
            cam, tid = k.split("/tag")
            edges = [0, 1, 2, 3, 4, 6, 8, 10, 13, 20]
            for lo, hi in zip(edges[:-1], edges[1:]):
                sel = [r for r in g if lo <= r["range_m"] < hi]
                if sel:
                    be = [r["body_err_m"] for r in sel]
                    w.writerow([LABEL, cam, tid, lo, hi, len(sel), round(float(np.median(be)), 4),
                                round(float(np.percentile(be, 95)), 4),
                                round(float(np.median([r["view_deg"] for r in sel])), 1)])
    print(json.dumps({k: v for k, v in res.items() if k != "per_camera_tag"}, indent=1))
    print(json.dumps(res["per_camera_tag"], indent=1))
    print(f"\nM1 {'PASS' if res['pass'] else 'FAIL'} -> {run_dir}")
    h.destroy_node()
    rclpy.try_shutdown()
    return 0 if res["pass"] else 1


if __name__ == "__main__":
    sys.exit(main())
