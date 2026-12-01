"""analysis/field_passes.py and analysis/process_field_runs.py: geometry estimators on synthetic detections, the
projection predictor vs the size-aware certificate, hover windows, run kinds and the taped touchdown error.
(The pass analysis is also validated against Gazebo ground truth on SITL shadow runs:
analysis/validate_field_passes_sitl.py -> results/field_passes_validation.)"""
import csv
import json
import math
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "analysis"))
import field_passes as F  # noqa: E402

FD = REPO / "field/pad/field_design"
LAY = yaml.safe_load(open(FD / "layout.yaml"))
CAMS = yaml.safe_load(open(FD / "cameras.yaml"))


def synth_obs(cam, veh, tag, pitch_deg=0.0, yaw_deg=0.0):
    """Synthetic detection: vehicle at veh (approach frame = ENU here, x along travel), tag centre at tag."""
    R_wb = F._rot("z", math.radians(yaw_deg)) @ F._rot("y", math.radians(pitch_deg))
    if cam == "down":
        x, z = np.array([1.0, 0, 0]), np.array([0, 0, -1.0])
    else:
        t = math.radians(CAMS["front"]["tilt_deg"])
        x, z = np.array([0, -1.0, 0]), np.array([math.cos(t), 0, -math.sin(t)])
    R_bc = np.column_stack([x, np.cross(z, x), z])
    pcam_w = veh + R_wb @ np.array(CAMS[cam]["T_body_optical"]["xyz_m"])
    p_cam = (R_wb @ R_bc).T @ (tag - pcam_w)
    return {"p_rel": tag - veh, "p_cam": p_cam, "p_local": tag.copy()}


@pytest.mark.parametrize("pitch", [-4.0, 0.0, 3.0])
def test_theta_eff_and_pitch_estimators_recover_truth(pitch):
    lay_x = np.array([0.0, 0.0, 0.0])
    o_f = synth_obs("front", np.array([-4.0, 0.3, 4.0]), lay_x, pitch)
    assert F.theta_eff(o_f, CAMS) == pytest.approx(
        CAMS["front"]["tilt_deg"] + pitch, abs=0.01)
    o_d = synth_obs("down", np.array([-1.2, 0.0, 3.0]), lay_x, pitch)
    assert F.pitch_from_down(o_d, CAMS) == pytest.approx(pitch, abs=0.01)


@pytest.mark.parametrize("h", [2.5, 3.0, 4.0])
def test_projection_equals_certificate_at_zero_attitude(h):
    th = CAMS["front"]["tilt_deg"]
    assert F.predict_overlap(LAY, CAMS, h, th) == pytest.approx(F.certificate(LAY, CAMS, h, th), abs=0.015)


def test_heading_lateral_estimate():
    a = float(LAY["approach_yaw_enu_rad"])
    # build a down detection in an approach-aligned frame, then rotate it into ENU by the approach yaw
    o = synth_obs("down", np.array([-1.0, 0.2, 3.0]), np.zeros(3), 2.0, yaw_deg=8.0)
    R = F._rot("z", a)
    o_enu = {"p_rel": R @ o["p_rel"], "p_cam": o["p_cam"], "p_local": o["p_local"]}
    psi, lat = F.heading_lateral([o_enu], LAY, CAMS)
    assert psi == pytest.approx(8.0, abs=0.01) and lat == pytest.approx(0.2, abs=0.01)


def test_hover_window_detection_fraction():
    obs = []
    for i in range(150):                                  # 10 s at 15 Hz, vehicle still, ID 0 at ~8 m
        o = synth_obs("front", np.array([-7.65, 0.0, 4.0]), np.array([0.65, 0.0, 0.0]))
        o.update({"t": 100.0 + i / 15.0, "camera": "front", "id": 0, "range": float(np.linalg.norm(o["p_cam"])),
                  "margin": 150.0, "px": 45.0})
        o["p_local"] = np.array([0.65, 0.0, 0.0])
        obs.append(o)
    w = F.hover_windows(obs, min_s=5.0)
    assert len(w) == 1 and w[0]["det_fraction_est"] == pytest.approx(1.0, abs=0.02)
    assert w[0]["range_median_m"] == pytest.approx(round(float(np.linalg.norm(obs[0]["p_cam"])), 2)) and w[0]["h_tag_median_m"] == pytest.approx(4.0, abs=0.01)


def test_hover_window_robust_to_detection_noise_and_ends_when_moving():
    rng = np.random.default_rng(1)
    obs = []
    for i in range(300):                                  # 10 s still (5 cm noise per frame), then 10 s at 1 m/s
        tt = i / 15.0
        x = -7.65 + (0.0 if tt < 10 else (tt - 10) * 1.0)
        o = synth_obs("front", np.array([x, 0.0, 4.0]), np.array([0.65, 0.0, 0.0]))
        o["p_rel"] = o["p_rel"] + np.r_[rng.normal(0, 0.05, 2), 0.0]
        o.update({"t": tt, "camera": "front", "id": 0, "range": 9.0, "margin": 150.0, "px": 45.0,
                  "p_local": np.array([0.65, 0.0, 0.0])})
        obs.append(o)
    w = F.hover_windows(obs, min_s=5.0)
    assert len(w) == 1 and w[0]["duration_s"] >= 9.0 and w[0]["t1"] <= 10.5


def write_run(d: Path, allow, zs, events=()):
    d.mkdir(parents=True)
    (d / "meta.json").write_text(json.dumps({"args": {"allow_commands": allow, "world_dir": str(FD),
                                                      "config": "hard_switch.yaml"}, "time_local": "x"}))
    with open(d / "obs.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "camera", "tag_id", "p_local", "yaw", "range", "p_rel", "p_cam", "view_deg", "decision_margin",
                    "px", "pose_dt_s", "pose_extrapolated"])
        for i, z in enumerate(zs):
            w.writerow([i * 0.1, "front", 0, json.dumps([0, 8, 0]), 0, 8, json.dumps([0, 8, -z]), json.dumps([0, 1, 8]),
                        60, 150, 40, 0.0, False])
    (d / "events.jsonl").write_text("".join(json.dumps(e) + "\n" for e in events))
    (d / "state.csv").write_text("t,phase,state,x,y,z,vx,vy,vz,yaw_cmd,h,err_est\n")


def test_process_field_runs_kinds_and_taped_touchdown(tmp_path):
    runs = tmp_path / "runs"
    write_run(runs / "F01_observe_carried", False, [0.4] * 10)
    write_run(runs / "F02_observe_flight", False, [0.3, 2.0, 4.0, 4.1])
    write_run(runs / "F03_cmd", True, [4.0] * 5, [
        {"event": "app_start", "tracked_descent": True},
        {"event": "phase", "phase": "CORE", "t": 0.0},
        {"event": "tracked_descent_end", "reason": "td_height", "h_est": 0.29, "t": 1.0}])
    sheet = tmp_path / "sheet.csv"
    with open(sheet, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["run", "touchdown", "touchdown_fwd_cm", "touchdown_right_cm", "touchdown_err_cm"])
        w.writerow(["F03_cmd", "yes", "3.0", "-4.0", "5.1"])
    out = tmp_path / "out"
    subprocess.run([sys.executable, str(REPO / "analysis/process_field_runs.py"), "--runs", str(runs), "--datasheet",
                    str(sheet), "--out", str(out)], check=True, capture_output=True)
    rows = {r["run"]: r for r in csv.DictReader(open(out / "field_runs.csv"))}
    assert rows["F01_observe_carried"]["run_kind"] == "observe_carried"
    assert rows["F02_observe_flight"]["run_kind"] == "observe_flight"
    c = rows["F03_cmd"]
    assert c["run_kind"] == "command" and c["td_end_reason"] == "td_height" and float(c["td_land_h_m"]) == 0.29
    assert float(c["touchdown_err_m"]) == pytest.approx(0.05) and c["success_10cm"] == "True"
    assert float(c["touchdown_err_sheet_mismatch_cm"]) == pytest.approx(0.1)


@pytest.mark.parametrize("hdg_deg,spacing", [(83.0, 0.655), (267.0, 0.74)])
def test_pad_from_data_recovers_axis_and_spacing(hdg_deg, spacing):
    """Both tags in the same down image: spacing and approach axis (landing -> guidance) come from p_rel only."""
    lay = {"approach_yaw_enu_rad": math.pi / 2, "b_enu_m": [0.0, -0.65, 0.0]}
    u = np.array([math.sin(math.radians(hdg_deg)), math.cos(math.radians(hdg_deg))])   # ENU of a compass heading
    rng = np.random.default_rng(1)
    obs = []
    for k in range(20):
        veh = rng.normal(0, 0.3, 2)
        land = np.array([0.0, 0.0])
        guid = land + spacing * u
        for tid, p in ((1, land), (0, guid)):
            pr = np.r_[p - veh + rng.normal(0, 0.003, 2), -2.0]
            obs.append({"t": 0.1 * k, "camera": "down", "id": tid, "p_rel": pr, "p_local": pr, "yaw": 0.0})
    lay2, info = F.pad_from_data(obs, lay)
    assert info["pad_source"] == "down_both_tags_same_frame"
    assert abs(info["pad_spacing_m"] - spacing) < 0.01
    assert abs(((info["pad_axis_heading_ekf_deg"] - hdg_deg + 180) % 360) - 180) < 1.0
    assert np.allclose(lay2["b_enu_m"][:2], -spacing * u, atol=0.01)
    assert lay["b_enu_m"] == [0.0, -0.65, 0.0]                      # input layout untouched



def test_process_field_runs_upper_bound_and_ground_test(tmp_path):
    """'Under about 1 in' rows: error = the bound, flagged, counted within 0.10 m; a command run without CORE is a
    ground test, not a landing."""
    runs = tmp_path / "runs"
    for name in ("R1_cmd", "R2_cmd"):
        write_run(runs / name, True, [4.0] * 5, [{"event": "app_start", "tracked_descent": True},
                                                {"event": "phase", "phase": "CORE", "t": 0.0}])
    write_run(runs / "G1_groundtest", True, [0.1] * 5, [{"event": "app_start", "tracked_descent": True}])
    sheet = tmp_path / "sheet.csv"
    sheet.write_text("run,touchdown,touchdown_fwd_cm,touchdown_right_cm,touchdown_err_cm,touchdown_err_max_cm\n"
                     "R1_cmd,yes,,,,2.54\nR2_cmd,yes,,,17.78,\n")
    out = tmp_path / "out"
    subprocess.run([sys.executable, str(REPO / "analysis/process_field_runs.py"), "--runs", str(runs), "--datasheet",
                    str(sheet), "--out", str(out)], check=True, capture_output=True)
    rows = {r["run"]: r for r in csv.DictReader(open(out / "field_runs.csv"))}
    assert rows["R1_cmd"]["touchdown_err_is_upper_bound"] == "True"
    assert float(rows["R1_cmd"]["touchdown_err_m"]) == pytest.approx(0.0254) and rows["R1_cmd"]["success_10cm"] == "True"
    assert rows["R2_cmd"]["touchdown_err_is_upper_bound"] == "False" and rows["R2_cmd"]["success_10cm"] == "False"
    assert rows["G1_groundtest"]["run_kind"] == "command_no_core"
