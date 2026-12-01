#!/usr/bin/env python3
"""Dynamic smoke test: ArduPilot SITL (Copter-4.6.3, gazebo-iris params) flying the generated vehicle.

Generates the default world, runs gz sim headless + ros_gz_bridge + touchdown_node, starts
sim_vehicle.py (no MAVProxy), then via pymavlink: GUIDED, arm, takeoff to the approach altitude,
hover, LAND, wait for disarm. Logs Gazebo ground truth to CSV. SIMULATION ONLY (127.0.0.1).
Checks: vehicle reaches altitude (ground truth), touchdown detector fires once, after LAND.
Outputs (git-ignored): data/sitl_smoke/<timestamp>/
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import json
import os
import subprocess
import sys
import time
from pathlib import Path

import yaml
from pymavlink import mavutil

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "scripts"))
import simproc  # noqa: E402

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402

ARDUPILOT = Path.home() / "ardupilot"


class GT(Node):
    def __init__(self, writer):
        super().__init__("himat_gt_logger")
        self.w, self.last = writer, None
        self.create_subscription(Odometry, "/himat/ground_truth/odom", self.cb, 50)

    def cb(self, m):
        p = m.pose.pose.position
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        self.last = (t, p.x, p.y, p.z)
        self.w.writerow([f"{t:.3f}", f"{p.x:.4f}", f"{p.y:.4f}", f"{p.z:.4f}"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", default="sitl_smoke")
    ap.add_argument("--hover-s", type=float, default=8.0)
    args = ap.parse_args()
    out = REPO / "data" / "sitl_smoke" / dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    out.mkdir(parents=True)
    subprocess.check_call([sys.executable, str(REPO / "scripts" / "gen_world.py"), "--quiet",
                           "--name", args.name])
    wdir = REPO / "sim" / "generated" / args.name
    man = yaml.safe_load((wdir / "manifest.yaml").read_text())
    alt = man["config"]["approach"]["altitude_m"]
    z0 = man["config"]["spawn"]["ground_z_m"]
    procs = simproc.Procs(out / "logs")
    res = {"label": "ArduPilot-SITL", "world": str(wdir), "altitude_target_m": alt, "events": {}}
    rclpy.init()
    f = open(out / "ground_truth.csv", "w", newline="")
    w = csv.writer(f)
    w.writerow(["sim_t_s", "x_enu_m", "y_enu_m", "z_m"])
    node = GT(w)
    td_json = out / "touchdown.json"

    def spin(dt_s):
        t_end = time.time() + dt_s
        while time.time() < t_end:
            rclpy.spin_once(node, timeout_sec=0.05)

    try:
        simproc.gz_server(procs, wdir)
        time.sleep(4)
        simproc.bridge(procs, wdir)
        procs.start("touchdown", [sys.executable, str(REPO / "scripts" / "touchdown_node.py"),
                                  "--manifest", str(wdir / "manifest.yaml"), "--out-json", str(td_json)])
        env = os.environ.copy()
        procs.start("sitl", [sys.executable, str(ARDUPILOT / "Tools/autotest/sim_vehicle.py"),
                             "-v", "ArduCopter", "-f", "gazebo-iris", "--model", "JSON",
                             "--no-mavproxy", "--no-rebuild", "-w"],
                    cwd=out, env=env)
        spin(5)
        m = mavutil.mavlink_connection("tcp:127.0.0.1:5760", retries=60)
        m.wait_heartbeat(timeout=60)
        res["events"]["heartbeat"] = time.time()
        m.mav.request_data_stream_send(m.target_system, m.target_component,
                                       mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)

        def wait_ready(timeout=120):
            t0 = time.time()
            while time.time() - t0 < timeout:
                spin(0.2)
                msg = m.recv_match(type="SYS_STATUS", blocking=False)
                ekf = m.recv_match(type="EKF_STATUS_REPORT", blocking=False)
                gps = m.messages.get("GPS_RAW_INT")
                ek = m.messages.get("EKF_STATUS_REPORT")
                if gps and gps.fix_type >= 3 and ek and (ek.flags & 0x10) and (ek.flags & 0x08):
                    return True
            return False
        res["checks"] = {"ekf_gps_ready": wait_ready()}
        m.set_mode("GUIDED")
        armed = False
        for _ in range(30):
            m.arducopter_arm()
            spin(1.0)
            hb = m.recv_match(type="HEARTBEAT", blocking=False) or m.messages.get("HEARTBEAT")
            if m.motors_armed():
                armed = True
                break
            m.recv_match(type="HEARTBEAT", blocking=True, timeout=2)
            if m.motors_armed():
                armed = True
                break
        res["checks"]["armed"] = armed
        if not armed:
            raise RuntimeError("could not arm (see logs/sitl.log)")
        m.mav.command_long_send(m.target_system, m.target_component,
                                mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, alt)
        t0 = time.time()
        zmax = 0.0
        while time.time() - t0 < 60:
            spin(0.2)
            if node.last:
                zmax = max(zmax, node.last[3])
                if node.last[3] - z0 >= 0.95 * alt:
                    break
        res["events"]["reached_alt_sim_t"] = node.last[0] if node.last else None
        spin(args.hover_s)
        hover = node.last
        m.set_mode("LAND")
        res["events"]["land_cmd_sim_t"] = node.last[0]
        t0 = time.time()
        while time.time() - t0 < 90:
            spin(0.2)
            if node.last:
                zmax = max(zmax, node.last[3])
            m.recv_match(type="HEARTBEAT", blocking=False)
            if not m.motors_armed() and td_json.exists():
                break
        spin(2)
        res["ground_truth_zmax_m"] = round(zmax, 3)
        res["hover_sample"] = hover
        res["checks"]["reached_altitude"] = zmax - z0 >= 0.95 * alt
        res["checks"]["disarmed_after_land"] = not m.motors_armed()
        td = json.loads(td_json.read_text()) if td_json.exists() else None
        res["touchdown"] = td
        res["checks"]["touchdown_detected_after_land_cmd"] = bool(
            td and td["touchdown_sim_time_s"] > res["events"]["land_cmd_sim_t"])
        res["pass"] = all(res["checks"].values())
    finally:
        procs.stop()
        node.destroy_node()
        rclpy.try_shutdown()
        f.close()
    (out / "summary.json").write_text(json.dumps(res, indent=1, default=str))
    print(json.dumps(res, indent=1, default=str))
    print(f"\nSITL SMOKE {'PASS' if res.get('pass') else 'FAIL'} -> {out}")
    return 0 if res.get("pass") else 1


if __name__ == "__main__":
    sys.exit(main())
