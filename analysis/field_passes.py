#!/usr/bin/env python3
"""Perception passes and hover range check from field-app run folders (label: field; same code on SITL runs).

  python analysis/field_passes.py --runs data/field/2026-11-30 [--bin <dataflash .BIN> ...] --out results/field_2026-11-30

Uses only what the field app (main 3d2b1a9) logs, obs.csv and events.jsonl, plus optionally the Pixhawk dataflash log
for the barometer. The world folder (layout.yaml, cameras.yaml) is the one the run used (meta.json args.world_dir),
or --world-dir.

PASSES: a pass is a first down-camera ID 1 detection after >= --pass-gap-s without one. For each pass:
- t_first_down_id1 / t_last_front_id0: the first down ID 1 detection of the pass, and the LAST front ID 0 detection
  of the contiguous front sighting (gaps < 1 s) that covers it (starting <= --look-back-s before; it may end after
  the first down detection: that is the overlap).
- along-track vehicle position s [m] relative to the landing-tag centre (negative = before the tag, along the approach
  direction of layout.yaml). From the detections themselves, drift-free:
    front ID 0: vehicle - L = -p_rel(ID 0) - b_enu;   down ID 1: vehicle - L = -p_rel(ID 1)
- observed overlap [m] = s_last_front - s_first_down (> 0: both tags were in view over that along-track span; < 0:
  a gap of that length). gap_s = t_first_down - t_last_front (> 0: time gap; <= 0: overlap).
- flown height: h_tag = base_link height above the tag plane from the tag measurement (-p_rel z) at both detections;
  h_ekf = EKF local altitude of base_link relative to the EKF origin (= p_local z - p_rel z); baro_alt from the .BIN
  (BARO.Alt) when given, time-aligned by cross-correlating EKF altitude (dataflash XKF1.PD vs the app). Both EKF and
  baro altitudes are relative to the take-off level of base_link, so height above ground ~ alt + rest height
  (0.22 m on the drone, 0.195 m in SITL); h_tag is above the tag plane directly.
- effective front tilt theta_eff [deg] = mount tilt + vehicle pitch, solved exactly (roll assumed 0, lever arm
  included) from the metric camera-frame tag position and the level-frame relative position; median of the LAST 3
  front detections (attitude at the endpoint). Vehicle pitch at the first down detection likewise from the down camera.
- predictions (field folder values: true lens edge angles, lever arms, tag sizes, L_par from the layout):
  pred_m_full_at_flown_m = the paper's size-aware certificate m_full(h_flown, theta_eff) (down camera straight down);
  pred_m_full_at_mount_tilt_m = the same at the mount tilt; pred_overlap_projected_endpoint_attitude_m = tag-corner
  projection with the measured attitude at each endpoint (front: theta_eff; down: its own pitch), heading offset and
  lateral offset. The projection equals the certificate when pitch = heading = lateral = 0 (unit test).
HOVER: windows where the vehicle is nearly still (horizontal speed < 0.2 m/s from consecutive front ID 0 vehicle
positions) for >= --hover-min-s with ID 0 in the front view: detection rate, detection fraction (estimate: rate / the
15 Hz detector cap; the app does not log processed frames without a tag), range, decision margin, pixel size.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np
import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "sim"))
from himat_sim import geometry as geo  # noqa: E402

LABEL = "field"
DET_CAP_HZ = 15.0


def load_obs(d: Path):
    p = d / "obs.csv"
    if not p.exists() or p.stat().st_size == 0:
        return []
    out = []
    for r in csv.DictReader(open(p)):
        out.append({"t": float(r["t"]), "camera": r["camera"], "id": int(r["tag_id"]),
                    "p_local": np.array(json.loads(r["p_local"])), "p_rel": np.array(json.loads(r["p_rel"])),
                    "p_cam": np.array(json.loads(r["p_cam"])), "range": float(r["range"]),
                    "margin": float(r["decision_margin"]), "px": float(r["px"]), "yaw": float(r["yaw"])})
    return out


def world(d: Path, override=None):
    meta = json.loads((d / "meta.json").read_text())
    wd = Path(override or meta["args"]["world_dir"]).expanduser()
    if not (wd / "layout.yaml").exists():                 # logs copied from the Pi: use the repo copy of the folder
        alt = REPO / "field" / "pad" / wd.name
        if not (alt / "layout.yaml").exists():
            raise FileNotFoundError(f"world folder {wd} not found (also not {alt}); pass --world-dir")
        wd = alt
    lay = yaml.safe_load(open(wd / "layout.yaml"))
    cams = yaml.safe_load(open(wd / "cameras.yaml"))
    return meta, wd, lay, cams


def pad_from_data(obs, lay, min_pairs=5):
    """Pad axis and spacing measured in the EKF frame from the run's own down-camera frames that contain BOTH tags
    (same image, so EKF drift and yaw error cancel). Returns a copy of `lay` with approach_yaw_enu_rad and b_enu_m
    replaced, plus info. Falls back to the landing-tag yaw (tag +y = approach direction, b_tagframe convention) with
    the layout spacing, then to the layout itself. The repo's field_design layout carries a placeholder heading."""
    import copy
    by = {}
    for o in obs:
        if o["camera"] == "down" and o["id"] in (0, 1):
            by.setdefault(o["t"], {})[o["id"]] = o
    v = np.array([m[0]["p_rel"][:2] - m[1]["p_rel"][:2] for m in by.values() if 0 in m and 1 in m])
    out = copy.deepcopy(lay)
    if len(v) >= min_pairs:
        ang = np.unwrap(np.arctan2(v[:, 1], v[:, 0]))
        a, sp, src = float(np.median(ang)), float(np.median(np.hypot(v[:, 0], v[:, 1]))), "down_both_tags_same_frame"
    else:
        ys = [o["yaw"] for o in obs if o["camera"] == "down" and o["id"] == 1 and "yaw" in o]
        if not ys:
            return out, {"pad_source": "layout"}
        a = float(np.median(np.unwrap(ys))) + math.pi / 2
        sp, src = float(np.linalg.norm(lay["b_enu_m"][:2])), "down_id1_yaw"
    u = np.array([math.cos(a), math.sin(a)])
    out["approach_yaw_enu_rad"] = a
    out["b_enu_m"] = [float(-sp * u[0]), float(-sp * u[1]), 0.0]
    return out, {"pad_source": src, "pad_n_frames": int(len(v)), "pad_spacing_m": round(sp, 4),
                 "pad_axis_heading_ekf_deg": round(math.degrees(math.atan2(u[0], u[1])) % 360, 2)}


def certificate(lay, cams, h, theta):
    """Size-aware m_full with the world folder's values (as analysis/certify_nominal, field folder inputs)."""
    hd, hf = cams["down"]["half_deg_true"], cams["front"]["half_deg_true"]
    md, mf = cams["down"]["T_body_optical"]["xyz_m"], cams["front"]["T_body_optical"]["xyz_m"]
    u = np.array([math.cos(lay["approach_yaw_enu_rad"]), math.sin(lay["approach_yaw_enu_rad"])])
    L_par = float(np.dot(np.array(lay["b_enu_m"][:2]), u))          # landing beyond guidance along travel (< 0)
    r = geo.feasibility_full_tag(h, hd["right"], hf["top"] + hf["bottom"], theta, L_par, 8.0,
                                 float(lay["landing"]["black_edge_m"]), float(lay["guidance"]["black_edge_m"]),
                                 x_down=md[0], z_down=md[2], x_front=mf[0], z_front=mf[2],
                                 alpha_near_deg=hf["bottom"], alpha_far_deg=hf["top"])
    return r["overlap_margin_full_tag_m"]


def _rot(axis, a):
    c, s_ = math.cos(a), math.sin(a)
    if axis == "y":
        return np.array([[c, 0, s_], [0, 1, 0], [-s_, 0, c]])
    return np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1]])


def _in_view(pts_world, cam_pos, R_wc, half):
    """All points inside a pinhole with the given edge half-angles (left/right/top/bottom; true lens edge angles)."""
    pc = (pts_world - cam_pos) @ R_wc                     # rows -> camera frame (x right, y down, z forward)
    if np.any(pc[:, 2] <= 1e-6):
        return False
    xr, yr = pc[:, 0] / pc[:, 2], pc[:, 1] / pc[:, 2]
    t = {k: math.tan(math.radians(v)) for k, v in half.items()}
    return bool(np.all((xr >= -t["left"]) & (xr <= t["right"]) & (yr >= -t["top"]) & (yr <= t["bottom"])))


def predict_overlap(lay, cams, h, theta_eff_deg, psi_deg=0.0, y_lat=0.0, ds=0.005, pitch_down_deg=None,
                    endpoints=False):
    """Predicted along-track overlap [m] by projecting the tag corners: s_last_front - s_first_down for a vehicle at
    height h (base_link above the tag plane), effective front tilt theta_eff (pitch = theta_eff - mount tilt applied to
    both cameras), heading offset psi from the approach direction and lateral offset y_lat. Approach frame: x along
    travel, y left, z up; landing tag at the origin, guidance tag at x = -L_par. With psi = y_lat = 0 this equals the
    size-aware certificate's m_full (checked in field/test/test_field_passes.py)."""
    u = np.array([math.cos(lay["approach_yaw_enu_rad"]), math.sin(lay["approach_yaw_enu_rad"])])
    L_par = float(np.dot(np.array(lay["b_enu_m"][:2]), u))
    sl, sg = float(lay["landing"]["black_edge_m"]), float(lay["guidance"]["black_edge_m"])
    sq = lambda c, e: np.array([[c[0] + dx * e / 2, c[1] + dy * e / 2, 0.0] for dx, dy in ((-1, -1), (1, -1), (1, 1), (-1, 1))])
    Lc, Gc = sq((0.0, 0.0), sl), sq((-L_par, 0.0), sg)
    pitch = math.radians(theta_eff_deg - cams["front"]["tilt_deg"])        # nose-down positive (front end)
    R_wb = _rot("z", math.radians(psi_deg)) @ _rot("y", pitch)           # body (FLU) -> approach frame
    # the down end may have its own attitude (the vehicle pitches between the two moments)
    pd_ = pitch if pitch_down_deg is None else math.radians(pitch_down_deg)
    R_wb_d = _rot("z", math.radians(psi_deg)) @ _rot("y", pd_)
    ax = {"down": (np.array([1.0, 0, 0]), np.array([0, 0, -1.0]))}
    tf = math.radians(cams["front"]["tilt_deg"])
    ax["front"] = (np.array([0, -1.0, 0]), np.array([math.cos(tf), 0, -math.sin(tf)]))
    R_bc = {}
    for c, (x, z) in ax.items():
        R_bc[c] = np.column_stack([x, np.cross(z, x), z])
    first_down = last_front = None
    for s_ in np.arange(-6.0, 3.0, ds):
        veh = np.array([s_, y_lat, h])
        pd = veh + R_wb_d @ np.array(cams["down"]["T_body_optical"]["xyz_m"])
        pf = veh + R_wb @ np.array(cams["front"]["T_body_optical"]["xyz_m"])
        if first_down is None and _in_view(Lc, pd, R_wb_d @ R_bc["down"], cams["down"]["half_deg_true"]):
            first_down = s_
        if _in_view(Gc, pf, R_wb @ R_bc["front"], cams["front"]["half_deg_true"]):
            last_front = s_
    if first_down is None or last_front is None:
        return (None, None, None) if endpoints else None
    ov = round(float(last_front - first_down), 3)
    return (ov, round(float(first_down), 3), round(float(last_front), 3)) if endpoints else ov


def body_vector(o, cam, cams):
    """Tag position relative to base_link in the BODY frame (FLU), from the metric camera-frame pose and the lever arm."""
    pc = np.asarray(o["p_cam"], float)
    if cam == "down":                                   # image right = body x (nose), image down = body -y, optical = -z
        x, z = np.array([1.0, 0, 0]), np.array([0, 0, -1.0])
    else:
        t = math.radians(cams["front"]["tilt_deg"])
        x, z = np.array([0, -1.0, 0]), np.array([math.cos(t), 0, -math.sin(t)])
    R_bc = np.column_stack([x, np.cross(z, x), z])
    return np.asarray(cams[cam]["T_body_optical"]["xyz_m"], float) + R_bc @ pc


def solve_pitch(vb, p_rel_z):
    """Pitch p [rad, nose-down +] with roll 0: world z of the body vector = -x sin p + z cos p = p_rel_z.
    rho cos(p - phi) = p_rel_z; the solution nearest 0."""
    A, B = vb[2], -vb[0]
    rho, phi = math.hypot(A, B), math.atan2(B, A)
    c = max(-1.0, min(1.0, p_rel_z / rho))
    return min((phi - math.acos(c), phi + math.acos(c)), key=abs)


def pitch_from_down(o, cams):
    """Vehicle pitch [deg, nose-down +] from one down-camera detection (roll assumed 0, lever arm included)."""
    return math.degrees(solve_pitch(body_vector(o, "down", cams), float(o["p_rel"][2])))


def theta_eff(o, cams):
    """Effective front tilt [deg] = mount tilt + vehicle pitch, from one front detection (roll assumed 0)."""
    return cams["front"]["tilt_deg"] + math.degrees(solve_pitch(body_vector(o, "front", cams), float(o["p_rel"][2])))


def heading_lateral(obs_down, lay, cams):
    """Vehicle heading offset from the approach direction [deg] and lateral offset [m] (+ = left of the approach line)
    from down-camera ID 1 detections: bearing of the tag in the levelled body frame vs in the level ENU frame.
    Median over the given detections; lever arm included, roll assumed 0."""
    a = float(lay["approach_yaw_enu_rad"])
    left = np.array([-math.sin(a), math.cos(a)])
    psi, lat = [], []
    for o in obs_down:
        pr = np.asarray(o["p_rel"], float)
        if math.hypot(pr[0], pr[1]) < 0.15:
            continue
        vb = body_vector(o, "down", cams)
        p = solve_pitch(vb, float(pr[2]))
        vl = _rot("y", p) @ vb                            # levelled body frame (heading still the vehicle's)
        d = math.degrees(math.atan2(pr[1], pr[0]) - math.atan2(vl[1], vl[0]) - a)
        psi.append((d + 180) % 360 - 180)
        lat.append(float(np.dot(-pr[:2], left)))
    if not psi:
        return None, None
    return float(np.median(psi)), float(np.median(lat))


def dataflash_alt(bin_path):
    """-> dict of arrays: t_boot [s], ekf_alt (XKF1 core 0: -PD), baro_alt (BARO instance 0 Alt)."""
    from pymavlink import mavutil
    m = mavutil.mavlink_connection(str(bin_path))
    ek, ba = [], []
    while True:
        msg = m.recv_match(type=["XKF1", "BARO"], blocking=False)
        if msg is None:
            break
        d = msg.to_dict()
        if msg.get_type() == "XKF1" and d.get("C", 0) == 0:
            ek.append((d["TimeUS"] * 1e-6, -d["PD"]))
        elif msg.get_type() == "BARO" and d.get("I", 0) == 0:
            ba.append((d["TimeUS"] * 1e-6, d["Alt"]))
    return np.array(ek), np.array(ba)


def align_offset(t_app, z_app, ek, around=None):
    """t_boot = t_app + offset, by maximizing the correlation of EKF altitude (coarse 1 s, then 0.02 s).
    around: search only +/- 3 s around this offset (consensus of the other runs in the same log)."""
    if len(t_app) < 20 or len(ek) < 20:
        return None, None
    grid = np.arange(t_app.min(), t_app.max(), 0.1)
    za = np.interp(grid, t_app, z_app)
    za = za - za.mean()

    def score(off):
        tb = grid + off
        ok = (tb >= ek[0, 0]) & (tb <= ek[-1, 0])
        if ok.sum() < 0.8 * len(grid):
            return -np.inf
        zb = np.interp(tb[ok], ek[:, 0], ek[:, 1])
        zb = zb - zb.mean()
        return float(np.dot(za[ok], zb) / (np.linalg.norm(za[ok]) * np.linalg.norm(zb) + 1e-9))
    lo, hi = ek[0, 0] - grid[0], ek[-1, 0] - grid[-1]
    if around is not None:
        lo, hi = max(lo, around - 3.0), min(hi, around + 3.0)
    if hi < lo:
        return None, None
    coarse = np.arange(lo, hi, 1.0)
    best = max(coarse, key=score) if len(coarse) else lo
    fine = np.arange(best - 1.0, best + 1.0, 0.02)
    best = max(fine, key=score)
    return float(best), score(best)


def clock_consensus(runs, bins, min_corr=0.999):
    """run name -> (bin index, consensus offset) from the median offset of the well-matched runs in each log."""
    found = {}
    for d in runs:
        obs = load_obs(d)
        if not obs:
            continue
        ta = np.array([o["t"] for o in obs])
        za = np.array([float(o["p_local"][2] - o["p_rel"][2]) for o in obs])
        best = None
        for bi, (ek, _) in enumerate(bins):
            o_, s_ = align_offset(ta, za, ek)
            if o_ is not None and (best is None or s_ > best[2]):
                best = (bi, o_, s_)
        if best:
            found[d.name] = best
    return _consensus(runs, bins, found, min_corr)


def _consensus(runs, bins, found, min_corr):
    out = {}
    for bi in range(len(bins)):
        good = [v[1] for v in found.values() if v[0] == bi and v[2] >= min_corr]
        if len(good) < 3:
            continue
        med = float(np.median(good))
        t0, t1 = bins[bi][0][0, 0], bins[bi][0][-1, 0]
        for d in runs:
            if d.name in found and found[d.name][0] != bi:     # its best match is another log: leave it
                continue
            obs = load_obs(d)
            if obs and t0 <= obs[0]["t"] + med and obs[-1]["t"] + med <= t1:
                out[d.name] = (bi, med)
    return out


def passes(obs, lay, cams, pass_gap_s=2.0, look_back_s=15.0, t_core=None, events=None):
    u = np.array([math.cos(lay["approach_yaw_enu_rad"]), math.sin(lay["approach_yaw_enu_rad"])])
    b = np.array(lay["b_enu_m"][:2])
    front = [o for o in obs if o["camera"] == "front" and o["id"] == 0]
    down = [o for o in obs if o["camera"] == "down" and o["id"] == 1]
    out, last_t = [], -1e9
    for o in down:
        if o["t"] - last_t < pass_gap_s:
            last_t = o["t"]
            continue
        last_t = o["t"]
        # front ID 0 sighting that covers the hand-over: the contiguous run of front detections (gaps < 1 s) that
        # starts within look_back_s before the first down ID 1 detection; its LAST detection may come after it
        tf = [f for f in front if o["t"] - look_back_s <= f["t"] <= o["t"] + look_back_s]
        prev = []
        if tf and tf[0]["t"] <= o["t"]:
            run = [tf[0]]
            for f_ in tf[1:]:
                if f_["t"] - run[-1]["t"] > 1.0:
                    if run[-1]["t"] >= o["t"] - 1.0:
                        break
                    run = [f_]
                else:
                    run.append(f_)
            prev = run if run[0]["t"] <= o["t"] else []
        rec = {"t_first_down_id1": round(o["t"], 3),
               "s_first_down_m": round(float(np.dot(-o["p_rel"][:2], u)), 3),
               "h_tag_at_first_down_m": round(float(-o["p_rel"][2]), 3),
               "h_ekf_at_first_down_m": round(float(o["p_local"][2] - o["p_rel"][2]), 3),
               "range_first_down_m": round(o["range"], 3)}
        if prev:
            f = prev[-1]
            # attitude AT the front endpoint: the vehicle pitches while it decelerates into the hand-over (SITL: ~1.5 deg
            # within the last 0.3 s), so a longer window biases the prediction (results/field_passes_validation)
            th = [theta_eff(x, cams) for x in prev[-3:]]
            the = float(np.median(th))
            h_mid = 0.5 * (float(-f["p_rel"][2]) + float(-o["p_rel"][2]))
            s_f = float(np.dot(-f["p_rel"][:2] - b, u))
            rec.update({"t_last_front_id0": round(f["t"], 3), "gap_s": round(o["t"] - f["t"], 3),
                        "s_last_front_m": round(s_f, 3),
                        "h_tag_at_last_front_m": round(float(-f["p_rel"][2]), 3),
                        "h_ekf_at_last_front_m": round(float(f["p_local"][2] - f["p_rel"][2]), 3),
                        "theta_eff_deg": round(the, 2),
                        "observed_overlap_m": round(s_f - rec["s_first_down_m"], 3),
                        "h_flown_m": round(h_mid, 3),
                        "pred_m_full_at_flown_m": round(certificate(lay, cams, h_mid, the), 3),
                        "pred_m_full_at_mount_tilt_m": round(certificate(lay, cams, h_mid, cams["front"]["tilt_deg"]), 3)})
            first_downs = [x for x in down if o["t"] <= x["t"] <= o["t"] + 1.0]
            psi, lat = heading_lateral(first_downs, lay, cams)
            rec["heading_offset_deg"] = None if psi is None else round(psi, 1)
            rec["lateral_offset_m"] = None if lat is None else round(lat, 3)
            rec["pred_overlap_projected_m"] = predict_overlap(lay, cams, h_mid, the, psi or 0.0, lat or 0.0)
            pdn = [pitch_from_down(x, cams) for x in down if o["t"] <= x["t"] <= o["t"] + 0.2]
            rec["pitch_down_at_first_down_deg"] = round(float(np.median(pdn)), 2) if pdn else None
            rec["pred_overlap_projected_endpoint_attitude_m"] = predict_overlap(
                lay, cams, h_mid, the, psi or 0.0, lat or 0.0,
                pitch_down_deg=rec["pitch_down_at_first_down_deg"]) if pdn else None
            rec["pred_covisible"] = rec["pred_m_full_at_flown_m"] > 0
            rec["obs_covisible"] = rec["gap_s"] < 0
        if events is not None:
            st = [e for e in events if e.get("event") == "transition" and e.get("t", 1e18) <= o["t"]]
            rec["controller_state"] = st[-1]["to"] if st else ("OBSERVE" if t_core is None else None)
        out.append(rec)
    return out


def hover_windows(obs, min_s=5.0, v_max=0.2, half_win_s=0.5):
    """Windows with ID 0 in the front view and the vehicle nearly still. Vehicle positions come from the detections
    (p_local - p_rel), which carry per-frame noise of several cm at 8-9 m, so speed is taken between 0.5 s medians
    about 0.5 s apart (median over [t, t + 0.5 s] vs median over [t - 0.5 s, t)). A window ends at a gap > 1 s without detections or when
    that speed exceeds v_max. Detection fraction is an ESTIMATE: rate / the 15 Hz detector cap (frames without a tag
    are not logged)."""
    f = [o for o in obs if o["camera"] == "front" and o["id"] == 0]
    if len(f) < 10:
        return []
    t = np.array([o["t"] for o in f])
    veh = np.array([(o["p_local"] - o["p_rel"])[:2] for o in f])
    still = np.zeros(len(f), bool)
    for i, ti in enumerate(t):
        a_ = (t >= ti) & (t <= ti + half_win_s)
        b_ = (t >= ti - half_win_s) & (t < ti)
        if a_.sum() >= 3 and b_.sum() >= 3:
            dt = np.median(t[a_]) - np.median(t[b_])
            still[i] = np.linalg.norm(np.median(veh[a_], 0) - np.median(veh[b_], 0)) / max(dt, 1e-3) <= v_max
    win, i = [], 0
    while i < len(f):
        if not still[i]:
            i += 1
            continue
        j = i
        while j + 1 < len(f) and still[j + 1] and t[j + 1] - t[j] <= 1.0:
            j += 1
        dur = t[j] - t[i]
        if dur >= min_s:
            oo = f[i:j + 1]
            rate = (len(oo) - 1) / dur
            win.append({"t0": round(t[i], 2), "t1": round(t[j], 2), "duration_s": round(dur, 1), "n_det": len(oo),
                        "det_rate_hz": round(rate, 2), "det_fraction_est": round(min(rate / DET_CAP_HZ, 1.0), 3),
                        "longest_gap_s": round(float(np.max(np.diff(t[i:j + 1]))), 2),
                        "range_median_m": round(float(np.median([x["range"] for x in oo])), 2),
                        "range_min_m": round(float(np.min([x["range"] for x in oo])), 2),
                        "range_max_m": round(float(np.max([x["range"] for x in oo])), 2),
                        "margin_median": round(float(np.median([x["margin"] for x in oo])), 1),
                        "margin_p5": round(float(np.percentile([x["margin"] for x in oo], 5)), 1),
                        "px_median": round(float(np.median([x["px"] for x in oo])), 1),
                        "h_tag_median_m": round(float(np.median([-x["p_rel"][2] for x in oo])), 2),
                        "pos_sd_m": round(float(np.linalg.norm(np.std(veh[i:j + 1], 0))), 3)})
        i = j + 1
    return win


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", required=True)
    ap.add_argument("--bin", nargs="*", default=[], help="Pixhawk dataflash logs of the session (for BARO)")
    ap.add_argument("--world-dir")
    ap.add_argument("--out", required=True)
    ap.add_argument("--pass-gap-s", type=float, default=2.0)
    ap.add_argument("--look-back-s", type=float, default=15.0)
    ap.add_argument("--hover-min-s", type=float, default=5.0)
    ap.add_argument("--label", default=LABEL)
    ap.add_argument("--layout-pad", action="store_true",
                    help="use the world folder's heading/spacing instead of measuring the pad from the down images")
    a = ap.parse_args()
    runs = sorted({Path(dp) for dp, _, fs in __import__("os").walk(Path(a.runs).expanduser(), followlinks=True)
                   if "meta.json" in fs})
    bins = [dataflash_alt(b) for b in a.bin]
    consensus = clock_consensus(runs, bins) if bins else {}
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    all_p, all_h, summ = [], [], {"label": a.label, "runs": {}}
    for d in runs:
        meta, wd, lay, cams = world(d, a.world_dir)
        obs = load_obs(d)
        pad = {"pad_source": "layout"}
        if not a.layout_pad:
            lay, pad = pad_from_data(obs, lay)
        ev = [json.loads(x) for x in open(d / "events.jsonl")] if (d / "events.jsonl").exists() else []
        t_core = next((e["t"] for e in ev if e.get("event") == "phase" and e.get("phase") == "CORE"), None)
        mode = "command" if meta["args"].get("allow_commands") else "observe"
        zmax = max((float(o["p_local"][2] - o["p_rel"][2]) for o in obs), default=float("nan"))
        kind = mode if not (zmax == zmax) or zmax >= 1.0 else "observe_carried_or_ground"
        ps = passes(obs, lay, cams, a.pass_gap_s, a.look_back_s, t_core, ev)
        off = sc = None
        if bins and obs:
            ta = np.array([o["t"] for o in obs])
            za = np.array([float(o["p_local"][2] - o["p_rel"][2]) for o in obs])
            for bi, (ek, ba) in enumerate(bins):
                o_, s_ = align_offset(ta, za, ek)
                if o_ is not None and (sc is None or s_ > sc):
                    off, sc, best, b_i = o_, s_, (ek, ba), bi
            # one log = one FCU boot, one Pi boot: the clock offset is the same for every run in it. A run whose
            # best match is far from the consensus of the other runs in that log matched the wrong flight
            cons = consensus.get(d.name)
            if cons is not None and (off is None or abs(off - cons[1]) > 2.0):
                ek, ba = bins[cons[0]]
                o_, s_ = align_offset(ta, za, ek, around=cons[1])
                off, sc, best = o_, s_, (ek, ba)
            if off is not None and sc is not None and sc > 0.9:
                ek, ba = best
                for p in ps:
                    for k, name in (("t_first_down_id1", "baro_alt_at_first_down_m"),
                                    ("t_last_front_id0", "baro_alt_at_last_front_m")):
                        if k in p:
                            p[name] = round(float(np.interp(p[k] + off, ba[:, 0], ba[:, 1])), 3)
                    p["dataflash_offset_s"], p["dataflash_corr"] = round(off, 3), round(sc, 6)
        for k, p in enumerate(ps):
            p.update({"label": a.label, "run": d.name, "run_kind": kind, "pass_index": k + 1, **pad})
        hw = hover_windows(obs, a.hover_min_s)
        for h in hw:
            h.update({"label": a.label, "run": d.name})
        all_p += ps
        all_h += hw
        summ["runs"][d.name] = {"kind": kind, "world_dir": str(wd), "n_obs": len(obs), "n_passes": len(ps),
                                "n_hover_windows": len(hw), "dataflash_alignment": {"offset_s": off, "corr": sc}, **pad}
    for name, rows in (("passes.csv", all_p), ("hover.csv", all_h)):
        if rows:
            with open(out / name, "w", newline="") as fh:
                w = csv.DictWriter(fh, fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
                w.writeheader()
                w.writerows(rows)
    (out / "summary.json").write_text(json.dumps(summ, indent=1, default=str))
    print(json.dumps(summ, indent=1, default=str))
    for p in all_p:
        print({k: p.get(k) for k in ("run", "run_kind", "controller_state", "h_flown_m", "theta_eff_deg", "gap_s",
                                     "observed_overlap_m", "pred_m_full_at_flown_m",
                                     "pred_overlap_projected_endpoint_attitude_m", "baro_alt_at_first_down_m")})


if __name__ == "__main__":
    main()
