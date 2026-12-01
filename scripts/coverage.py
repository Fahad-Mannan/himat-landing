#!/usr/bin/env python3
"""Eval-only coverage logger (label ArduPilot-SITL). GROUND TRUTH ONLY; never used by the controller.

For every camera frame and every tag: predicted visibility from the ground-truth camera pose and the
pinhole model (in FOV, pixel size, viewing angle, range, distance of the nearest corner to the image
border) and the theory overlap margin m(h, theta_eff) with theta_eff = mount tilt + ground-truth vehicle
pitch, against the actual apriltag_ros result for that frame (processed? detected?).

  scripts/coverage.py <run_dir> --world <sim/generated/NAME>     (run_once.py calls compute() itself)

Writes <run_dir>/coverage.csv (one row per frame x tag) and returns a summary dict:
predicted vs observed co-visibility (front ID 0 together with down ID 1), and detection rate among
predicted-in-FOV frames by range and by viewing angle.
Finding (2026-11-27 validation run): apriltag_ros also reports tags with a corner up to ~50 px OUTSIDE the
image (edges fitted from the visible part), so "all four corners in FOV" is conservative; such frames are
counted in detected_but_pred_out_of_fov.
"pred_visible" = in FOV and pixel size >= PX_MIN and view angle <= VIEW_MAX: PLACEHOLDER thresholds until
the Phase 3 bench detection model exists (sim detection ranges are optimistic).
"""
from __future__ import annotations

import argparse
import bisect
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

PX_MIN = 10.0          # PLACEHOLDER (Phase 3)
VIEW_MAX_DEG = 75.0    # PLACEHOLDER (Phase 3)
RANGE_BINS = [0, 0.5, 1, 2, 3, 4, 6, 8, 10, 13, 20]
VIEW_BINS = [0, 15, 30, 45, 60, 75, 90]


def quat_to_R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class GtInterp:
    def __init__(self, gt):
        self.t = np.array([g[0] for g in gt])
        self.p = np.array([g[1:4] for g in gt])
        self.q = np.array([g[4:8] for g in gt])

    def at(self, t):
        i = bisect.bisect_left(self.t, t)
        if i <= 0 or i >= len(self.t):
            return None
        t0, t1 = self.t[i - 1], self.t[i]
        if t1 - t0 > 0.1:
            return None
        a = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
        p = (1 - a) * self.p[i - 1] + a * self.p[i]
        q = self.q[i] if a > 0.5 else self.q[i - 1]
        return p, quat_to_R(q)


def tag_corners(tag):
    x, y, _, _, _, yaw = tag["pose"]
    z = tag["core_height_m"]
    s = tag["black_edge_m"] / 2
    c, sn = math.cos(yaw), math.sin(yaw)
    R = np.array([[c, -sn], [sn, c]])
    pts = [np.array([x, y]) + R @ np.array(v) for v in ((-s, -s), (s, -s), (s, s), (-s, s))]
    return np.array([x, y, z]), np.array([[p[0], p[1], z] for p in pts])


def project(cam, p_wb, R_wb, P):
    t_bc = np.array(cam["T_body_optical"]["xyz_m"])
    R_bo = np.array(cam["T_body_optical"]["R"])
    p_wc = p_wb + R_wb @ t_bc
    R_wc = R_wb @ R_bo
    pc = (P - p_wc) @ R_wc               # rows: points in the optical frame
    fx, _, cx, _, fy, cy = cam["K"][:6]
    if np.any(pc[:, 2] <= 1e-6):
        return None, p_wc
    uv = np.column_stack([fx * pc[:, 0] / pc[:, 2] + cx, fy * pc[:, 1] / pc[:, 2] + cy])
    return uv, p_wc


def compute(run_dir: Path, world_dir: Path, gt, frames: dict, dets: dict, t_lo=None, t_hi=None) -> dict:
    cams = yaml.safe_load((world_dir / "cameras.yaml").read_text())
    man = yaml.safe_load((world_dir / "manifest.yaml").read_text())
    tags = man["derived"]["tags"]
    feas_in = man["derived"]["feasibility"]["inputs"]
    tilt = man["config"]["cameras"]["front"]["tilt_deg"]
    G = GtInterp(gt)
    tagc = {t["id"]: (t, *tag_corners(t)) for t in tags}
    role = {t["id"]: t["role"] for t in tags}
    det_by = {c: {round(d[0], 4): d for d in dets.get(c, [])} for c in cams}
    rows = []
    for cname, cam in cams.items():
        W, H = cam["width"], cam["height"]
        for tf in frames.get(cname, []):
            if (t_lo is not None and tf < t_lo) or (t_hi is not None and tf > t_hi):
                continue
            g = G.at(tf)
            if g is None:
                continue
            p_wb, R_wb = g
            pitch_down = math.degrees(math.asin(max(-1.0, min(1.0, -R_wb[2, 0]))))
            th_eff = tilt + pitch_down
            h = float(p_wb[2])
            m = geo.feasibility(h=max(h, 0.05), beta_d_deg=feas_in["beta_d_deg"], alpha_f_deg=feas_in["alpha_f_deg"],
                                theta_deg=th_eff, L_par=feas_in["L_par_m"], R_acq=feas_in["R_acq_m"],
                                offset=feas_in["offset_m"])["overlap_margin_m"]
            fti = man["derived"]["feasibility"].get("full_tag", {}).get("inputs")
            m_full = None if fti is None else geo.feasibility_full_tag(
                h=max(h, 0.05), beta_d_deg=fti.get("beta_d_deg", feas_in["beta_d_deg"]), alpha_f_deg=feas_in["alpha_f_deg"],
                theta_deg=th_eff, L_par=feas_in["L_par_m"], R_acq=feas_in["R_acq_m"], s_landing=fti["s_landing_m"],
                s_guidance=fti["s_guidance_m"], x_down=fti["x_down_m"], z_down=fti["z_down_m"],
                x_front=fti["x_front_m"], z_front=fti["z_front_m"], alpha_near_deg=fti.get("alpha_near_deg"),
                alpha_far_deg=fti.get("alpha_far_deg"))["overlap_margin_full_tag_m"]
            d = det_by[cname].get(round(tf, 4))
            det_ids = {x[0]: x for x in d[2]} if d else {}
            for tid, (tag, ctr, P) in tagc.items():
                uv, p_wc = project(cam, p_wb, R_wb, P)
                rng = float(np.linalg.norm(p_wc - ctr))
                v = p_wc - ctr
                view = math.degrees(math.acos(max(-1.0, min(1.0, v[2] / max(np.linalg.norm(v), 1e-9)))))
                if uv is None:
                    in_fov, px, border = False, 0.0, -1e9
                else:
                    border = float(min(uv[:, 0].min(), W - uv[:, 0].max(), uv[:, 1].min(), H - uv[:, 1].max()))
                    in_fov = border >= 0
                    px = float(np.mean([np.linalg.norm(uv[i] - uv[(i + 1) % 4]) for i in range(4)]))
                pred_vis = in_fov and px >= PX_MIN and view <= VIEW_MAX_DEG
                dd = det_ids.get(tid)
                det_px = cerr = None
                if dd is not None:
                    c4 = np.array(dd[2])
                    det_px = float(np.mean([np.linalg.norm(c4[i] - c4[(i + 1) % 4]) for i in range(4)]))
                    if uv is not None:
                        cerr = float(np.linalg.norm(uv.mean(0) - c4.mean(0)))   # predicted vs detected centroid
                rows.append({"t": round(tf, 4), "camera": cname, "tag_id": tid, "role": role[tid],
                             "h_m": round(h, 3), "pitch_down_deg": round(pitch_down, 2),
                             "theta_eff_deg": round(th_eff, 2), "margin_m_theory": m, "margin_full_tag_m_theory": m_full,
                             "pred_in_fov": in_fov, "pred_px": round(px, 1), "pred_view_deg": round(view, 1),
                             "pred_range_m": round(rng, 3), "pred_border_px": round(border, 1),
                             "pred_visible": pred_vis, "processed": d is not None,
                             "detected": dd is not None, "det_px": None if det_px is None else round(det_px, 1),
                             "det_margin": None if dd is None else round(dd[1], 1),
                             "centroid_err_px": None if cerr is None else round(cerr, 2)})
    with open(run_dir / "coverage.csv", "w", newline="") as f:
        if rows:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
    return summarize(rows, man)


def _windows(ts, dt_max):
    """contiguous segments of a sorted time list (gap <= dt_max)."""
    seg = []
    for t in ts:
        if seg and t - seg[-1][1] <= dt_max:
            seg[-1][1] = t
        else:
            seg.append([t, t])
    return seg


def summarize(rows, man):
    out = {"thresholds_placeholder": {"px_min": PX_MIN, "view_max_deg": VIEW_MAX_DEG}}
    land_id = next(t["id"] for t in man["derived"]["tags"] if t["role"] == "landing")
    guid_id = next(t["id"] for t in man["derived"]["tags"] if t["role"] == "guidance")
    rate = min(man["config"]["render_profiles"][man["config"]["profile"]][c]["rate_hz"] for c in ("down", "front"))
    dt = 1.0 / rate
    by = {}
    for r in rows:
        by.setdefault((r["camera"], r["tag_id"]), []).append(r)
    # per camera/tag agreement
    for (c, tid), rs in sorted(by.items()):
        rs = [r for r in rs if r["processed"]]
        n_pred = sum(r["pred_in_fov"] for r in rs)
        n_det = sum(r["detected"] for r in rs)
        n_both = sum(r["pred_in_fov"] and r["detected"] for r in rs)
        n_det_outside = sum(r["detected"] and not r["pred_in_fov"] for r in rs)
        k = f"{c}/tag{tid}"
        out[k] = {"frames": len(rs), "pred_in_fov": n_pred, "detected": n_det,
                  "detected_given_pred_in_fov": round(n_both / n_pred, 4) if n_pred else None,
                  "detected_but_pred_out_of_fov": n_det_outside}
        ce = [r["centroid_err_px"] for r in rs if r["detected"] and r["pred_in_fov"] and r["centroid_err_px"] is not None]
        if ce:
            out[k]["centroid_err_px_median_p95"] = [round(float(np.median(ce)), 2), round(float(np.percentile(ce, 95)), 2)]
        bo = [r["pred_border_px"] for r in rs if r["detected"] and not r["pred_in_fov"]]
        if bo:
            out[k]["detected_out_of_fov_worst_border_px"] = round(float(min(bo)), 1)
        px_err = [r["det_px"] - r["pred_px"] for r in rs if r["detected"] and r["pred_in_fov"]]
        if px_err:
            out[k]["px_pred_minus_det_median"] = round(float(-np.median(px_err)), 2)
            out[k]["px_abs_err_p95"] = round(float(np.percentile(np.abs(px_err), 95)), 2)
        rb = []
        for lo, hi in zip(RANGE_BINS[:-1], RANGE_BINS[1:]):
            sel = [r for r in rs if r["pred_in_fov"] and lo <= r["pred_range_m"] < hi]
            if sel:
                rb.append([lo, hi, len(sel), round(sum(r["detected"] for r in sel) / len(sel), 3)])
        vb = []
        for lo, hi in zip(VIEW_BINS[:-1], VIEW_BINS[1:]):
            sel = [r for r in rs if r["pred_in_fov"] and lo <= r["pred_view_deg"] < hi]
            if sel:
                vb.append([lo, hi, len(sel), round(sum(r["detected"] for r in sel) / len(sel), 3)])
        out[k]["det_rate_by_range"] = rb      # [lo, hi, n_pred_in_fov, detection rate]
        out[k]["det_rate_by_view"] = vb
    # co-visibility: front sees the guidance tag and down sees the landing tag (main configuration)
    fg = {r["t"]: r for r in by.get(("front", guid_id), [])}
    dl = {r["t"]: r for r in by.get(("down", land_id), [])}
    ts = sorted(fg)
    dl_t = sorted(dl)

    def pair(t):                                 # nearest down frame within half a frame period
        i = bisect.bisect_left(dl_t, t)
        best = None
        for j in (i - 1, i):
            if 0 <= j < len(dl_t) and abs(dl_t[j] - t) <= 0.5 * dt and (
                    best is None or abs(dl_t[j] - t) < abs(best - t)):
                best = dl_t[j]
        return None if best is None else dl[best]
    pred_t, obs_t, pvis_t = [], [], []
    for t in ts:
        b = pair(t)
        if b is None:
            continue
        a = fg[t]
        if a["pred_in_fov"] and b["pred_in_fov"]:
            pred_t.append(t)
        if a["pred_visible"] and b["pred_visible"]:
            pvis_t.append(t)
        if a["detected"] and b["detected"]:
            obs_t.append(t)
    for name, tt in (("pred_in_fov", pred_t), ("pred_visible", pvis_t), ("observed", obs_t)):
        seg = _windows(tt, 1.5 * dt)
        out[f"covis_{name}"] = {"n_frames": len(tt), "duration_s": round(len(tt) * dt, 3),
                                "first_t": tt[0] if tt else None, "last_t": tt[-1] if tt else None,
                                "longest_segment_s": round(max((b - a + dt for a, b in seg), default=0.0), 3),
                                "n_segments": len(seg)}
    both = set(pred_t) & set(obs_t)
    out["covis_agreement"] = {"pred_and_obs": len(both), "pred_only": len(set(pred_t) - set(obs_t)),
                              "obs_only": len(set(obs_t) - set(pred_t))}
    # theory margin and effective tilt along the approach (front frames, h > 2 m)
    th = [r["theta_eff_deg"] for r in by.get(("front", guid_id), []) if r["h_m"] > 2.0]
    if th:
        out["theta_eff_deg_p5_med_p95_above_2m"] = [round(float(np.percentile(th, 5)), 2),
                                                     round(float(np.median(th)), 2), round(float(np.percentile(th, 95)), 2)]
    if pred_t:
        mm = [fg[t]["margin_m_theory"] for t in pred_t]
        out["margin_m_theory_during_pred_covis_median"] = round(float(np.median(mm)), 3)
        mf = [fg[t]["margin_full_tag_m_theory"] for t in pred_t if fg[t]["margin_full_tag_m_theory"] is not None]
        if mf:
            out["margin_full_tag_m_theory_during_pred_covis_median"] = round(float(np.median(mf)), 3)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run_dir")
    ap.add_argument("--world", required=True)
    a = ap.parse_args()
    rd = Path(a.run_dir)
    gt = [tuple(float(r[k]) for k in ("t", "x", "y", "z", "qx", "qy", "qz", "qw"))
          for r in csv.DictReader(open(rd / "gt.csv"))]
    frames = {}
    for r in csv.DictReader(open(rd / "frames.csv")):
        frames.setdefault(r["camera"], []).append(float(r["t"]))
    dets = json.loads((rd / "detections.json").read_text())
    s = json.loads((rd / "summary.json").read_text())
    m = s["metrics"]
    t_lo = None
    ev = json.loads((rd / "events.json").read_text())
    t_lo = next((e["t"] for e in ev if e.get("event") == "phase" and e.get("phase") == "CORE"), None)
    out = compute(rd, Path(a.world), gt, frames, dets, t_lo, m.get("touchdown_t"))
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
