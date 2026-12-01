#!/usr/bin/env python3
"""Bench AprilTag detection test on the Pi (plain Python, no ROS). Label: bench.

Runs the same AprilTag library and settings as the sim (tag36h11, max_hamming 0, decimate 1, blur 0, refine,
4 threads; field/himat_field/apriltag_detect.py) on the down and/or front camera and logs, per processed frame:
detector rate, latency, and per detection the decision margin, pixel size, hamming and border distance.
Each camera runs in its own process; a grabber thread keeps only the newest frame, so the logged rate is the
real processing rate (frames the detector could not keep up with are counted as dropped, not queued).

  # both cameras at flight settings, 60 s, label the condition (tags at known positions):
  python3 field/tools/bench_detect.py --camera both --duration 60 --label "ID0 at 6 m, ID1 at 2 m, indoor"
  # one camera, fixed exposure, 2 detector threads, save every 15th frame for offline analysis:
  python3 field/tools/bench_detect.py --camera down --exposure-us 2000 --threads 2 --save-every 15 --duration 30
  # both cameras with 2 threads each (the Pi 4 has 4 cores; this is the realistic split for the field app):
  python3 field/tools/bench_detect.py --camera both --threads 2 --duration 60

Output: data/bench/<YYYYmmdd_HHMMSS>_<label>/ (git-ignored on the OMEN; copy it back):
  meta.json          cameras (driver info, sensor modes), detector backend/version/settings, clocks, args
  frames_<cam>.csv   per processed frame: seq, t_sensor_ns, t_recv_ns, t_det_start/end_ns, detect_s,
                     latency_sensor_to_result_s (only if the driver timestamp is on CLOCK_MONOTONIC or
                     BOOTTIME; see 'latency_clock'), n_tags, exposure_us, gain
  dets_<cam>.csv     per detection: seq, id, hamming, decision_margin, px_mean, px_min_edge, border_px, centre, corners
  summary.json       per camera: captured fps, processed rate Hz, processed fraction, detect time p50/p95,
                     latency p50/p95, per tag: detection fraction of processed frames, margin and px median/min
  frames/            optional saved grey frames (--save-every N)
"""
from __future__ import annotations

import argparse
import csv
import json
import multiprocessing as mp
import os
import re
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from himat_field.apriltag_detect import TagDetector  # noqa: E402
from himat_field.cameras import DirSource, LatestFrameGrabber, clock_offsets, open_camera, startup_check  # noqa: E402


def pct(a, q):
    return float(np.percentile(a, q)) if len(a) else None


def run_camera(cam, args, out, ready, start_ev, result_q):
    try:
        if cam == "down":
            src = open_camera("down", width=args.down_size[0], height=args.down_size[1], fps=args.down_fps,
                              exposure_us=args.exposure_us, gain=args.gain)
        elif cam == "front":
            src = open_camera("front", device=args.device, width=args.front_size[0], height=args.front_size[1],
                              fps=args.front_fps)
        else:
            src = DirSource(args.dir, name="dir", loop=True, fps=args.dir_fps)
        frames0 = startup_check(src)                            # 2-D uint8 at the expected size, or fail now
        det = TagDetector(threads=args.threads, decimate=args.decimate, refine_edges=not args.no_refine_edges)
    except Exception as e:                                      # noqa: BLE001
        result_q.put({"camera": cam, "error": f"start: {e!r}"})
        ready.set()
        return
    clocks = clock_offsets()
    grab = LatestFrameGrabber(src)
    ready.set()
    start_ev.wait()
    fr_rows, det_rows = [], []
    seq, n_proc = 0, 0
    run_error = None
    period = 1.0 / args.rate_hz if args.rate_hz else 0.0
    t_next = time.monotonic()
    first_seq = None
    clock = None
    t_end = time.monotonic() + args.duration
    save_dir = out / "frames" if args.save_every else None
    if save_dir:
        save_dir.mkdir(exist_ok=True)
    while time.monotonic() < t_end:
        if period:                                              # optional detector rate cap (field: 15 Hz)
            w = t_next - time.monotonic()
            if w > 0:
                time.sleep(w)
            t_next = max(t_next + period, time.monotonic())
        f = grab.latest(seq, timeout=2.0)
        if f is None:
            if grab.error:
                break
            continue
        if first_seq is None:
            first_seq = f.seq
        seq = f.seq
        t0 = time.monotonic_ns()
        try:
            dets, dt = det.detect(f.gray)
        except Exception as e:                                  # noqa: BLE001  (report instead of dying silently)
            run_error = f"detect: {e!r} (frame {getattr(f.gray, 'shape', None)} {getattr(f.gray, 'dtype', None)})"
            break
        t1 = time.monotonic_ns()
        n_proc += 1
        lat = None
        if f.t_sensor_ns:
            if clock is None:                                   # decide the driver clock once, from the first frame
                d_mono = t1 - f.t_sensor_ns
                d_boot = d_mono + clocks.get("boottime_minus_monotonic_ns", 0)
                clock = "monotonic" if 0 <= d_mono < 2e9 else ("boottime" if 0 <= d_boot < 2e9 else "unknown")
            if clock == "monotonic":
                lat = (t1 - f.t_sensor_ns) * 1e-9
            elif clock == "boottime":
                lat = (t1 + clocks["boottime_minus_monotonic_ns"] - f.t_sensor_ns) * 1e-9
        fr_rows.append({"seq": f.seq, "t_sensor_ns": f.t_sensor_ns, "t_recv_ns": f.t_recv_ns, "t_det_start_ns": t0,
                        "t_det_end_ns": t1, "detect_s": round(dt, 5),
                        "recv_to_result_s": round((t1 - f.t_recv_ns) * 1e-9, 5),
                        "latency_sensor_to_result_s": None if lat is None else round(lat, 5), "n_tags": len(dets),
                        "exposure_us": f.meta.get("exposure_us"), "gain": f.meta.get("gain")})
        for d in dets:
            det_rows.append({"seq": f.seq, "id": d["id"], "hamming": d["hamming"],
                             "decision_margin": round(d["decision_margin"], 2), "px_mean": round(d["px_mean"], 2),
                             "px_min_edge": round(d["px_min_edge"], 2), "border_px": round(d["border_px"], 1),
                             "cx": d["center"][0], "cy": d["center"][1],
                             "corners": " ".join(f"{x:.1f}" for c in d["corners"] for x in c)})
        if save_dir and n_proc % args.save_every == 0:
            import cv2
            cv2.imwrite(str(save_dir / f"{cam}_{f.seq:06d}.png"), f.gray)
        if args.verbose and n_proc % 30 == 0:
            el = (t1 - fr_rows[0]["t_det_start_ns"]) * 1e-9
            print(f"[{cam}] {n_proc / max(el, 1e-6):5.1f} Hz processed, last detect {dt * 1e3:5.1f} ms, "
                  f"tags {[d['id'] for d in dets]}", flush=True)
    n_cap = grab.n_captured
    grab.stop()
    for name, rows in ((f"frames_{cam}.csv", fr_rows), (f"dets_{cam}.csv", det_rows)):
        with open(out / name, "w", newline="") as fh:
            keys = list(rows[0].keys()) if rows else ["seq"]
            w = csv.DictWriter(fh, fieldnames=keys)
            w.writeheader()
            w.writerows(rows)
    span = ((fr_rows[-1]["t_det_end_ns"] - fr_rows[0]["t_det_start_ns"]) * 1e-9) if len(fr_rows) > 1 else None
    seq_span = (fr_rows[-1]["seq"] - first_seq + 1) if fr_rows else 0
    dt_s = np.array([r["detect_s"] for r in fr_rows])
    lat = np.array([r["latency_sensor_to_result_s"] for r in fr_rows if r["latency_sensor_to_result_s"] is not None])
    r2r = np.array([r["recv_to_result_s"] for r in fr_rows])
    summ = {"camera": cam, "camera_info": src.info, "detector": det.info(), "startup_frames": frames0,
            "rate_cap_hz": args.rate_hz or None, "n_processed": n_proc,
            "n_captured_total": n_cap, "frames_in_processed_span": seq_span,
            "processed_rate_hz": None if not span else round((n_proc - 1) / span, 2),
            "captured_fps": None if not span else round((seq_span - 1) / span, 2),
            "processed_fraction": None if not seq_span else round(n_proc / seq_span, 4),
            "detect_s_p50": pct(dt_s, 50), "detect_s_p95": pct(dt_s, 95), "detect_s_max": pct(dt_s, 100),
            "recv_to_result_s_p50": pct(r2r, 50), "recv_to_result_s_p95": pct(r2r, 95),
            "latency_clock": clock, "latency_sensor_to_result_s_p50": pct(lat, 50),
            "latency_sensor_to_result_s_p95": pct(lat, 95), "tags": {}}
    ids = sorted({r["id"] for r in det_rows})
    for tid in ids:
        rs = [r for r in det_rows if r["id"] == tid]
        m = np.array([r["decision_margin"] for r in rs])
        px = np.array([r["px_mean"] for r in rs])
        summ["tags"][str(tid)] = {"n_detections": len(rs), "frames_with_tag": len({r["seq"] for r in rs}),
                                  "detection_fraction_of_processed": round(len({r["seq"] for r in rs}) / max(n_proc, 1), 4),
                                  "decision_margin_median": pct(m, 50), "decision_margin_min": pct(m, 0),
                                  "decision_margin_p5": pct(m, 5), "px_mean_median": pct(px, 50),
                                  "px_mean_min": pct(px, 0)}
    summ["error"] = run_error or (grab.error if grab.error and grab.error != "end_of_source" else None)
    result_q.put(summ)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--camera", choices=["down", "front", "both", "dir"], default="both")
    ap.add_argument("--duration", type=float, default=60.0)
    ap.add_argument("--label", default="bench")
    ap.add_argument("--threads", type=int, default=2, help="detector threads PER camera (field default 2; sim: 4)")
    ap.add_argument("--decimate", type=float, default=2.0, help="field default 2 (Pi 4 bench 2026-11-29); sim: 1")
    ap.add_argument("--no-refine-edges", action="store_true", help="refine_edges is ON by default")
    ap.add_argument("--rate-hz", type=float, default=0.0, help="cap on the detector rate per camera (field: 15; 0 = off)")
    ap.add_argument("--down-size", type=int, nargs=2, default=[1456, 1088])
    ap.add_argument("--down-fps", type=float, default=60.0)
    ap.add_argument("--front-size", type=int, nargs=2, default=[960, 600])
    ap.add_argument("--front-fps", type=float, default=60.0)
    ap.add_argument("--device", default="auto", help="front camera: /dev/v4l/by-id/<name> or auto (stable path)")
    ap.add_argument("--exposure-us", type=int)
    ap.add_argument("--gain", type=float)
    ap.add_argument("--dir", help="--camera dir: replay images (testing on the OMEN)")
    ap.add_argument("--dir-fps", type=float, default=30.0)
    ap.add_argument("--save-every", type=int, default=0)
    ap.add_argument("--out-root", default=str(Path(__file__).resolve().parents[2] / "data" / "bench"))
    ap.add_argument("--verbose", action="store_true")
    a = ap.parse_args()
    cams = ["down", "front"] if a.camera == "both" else [a.camera]
    slug = re.sub(r"[^A-Za-z0-9_.-]+", "_", a.label)[:40]
    out = Path(a.out_root).expanduser() / f"{time.strftime('%Y%m%d_%H%M%S')}_{slug}"
    out.mkdir(parents=True, exist_ok=True)
    meta = {"label": "bench", "tool": "field/tools/bench_detect.py", "condition": a.label, "args": vars(a),
            "time_local": time.strftime("%Y-%m-%d %H:%M:%S"), "clocks": clock_offsets(), "cpu_count": os.cpu_count()}
    try:
        meta["uname"] = " ".join(os.uname())
        meta["loadavg_start"] = os.getloadavg()
        t = Path("/sys/class/thermal/thermal_zone0/temp")
        meta["cpu_temp_c_start"] = int(t.read_text()) / 1000 if t.exists() else None
    except Exception:                                           # noqa: BLE001
        pass
    ctx = mp.get_context("spawn")
    q = ctx.Queue()
    start_ev = ctx.Event()
    procs, readies = [], []
    for c in cams:
        r = ctx.Event()
        p = ctx.Process(target=run_camera, args=(c, a, out, r, start_ev, q), daemon=True)
        p.start()
        procs.append(p)
        readies.append(r)
    for r in readies:
        r.wait(30)
    print(f"running {cams} for {a.duration:.0f} s -> {out}", flush=True)
    start_ev.set()
    # collect results; exit as soon as one camera process dies or reports an error (no hang on a dead process)
    res, t_dead = [], time.monotonic() + a.duration + 60
    import queue as _queue
    while len(res) < len(cams) and time.monotonic() < t_dead:
        try:
            r = q.get(timeout=0.5)
            res.append(r)
            if r.get("error"):
                print(f"[{r['camera']}] ERROR {r['error']} -> stopping the other camera(s)", flush=True)
                break
        except _queue.Empty:
            pass
        got = {r["camera"] for r in res}
        dead = [c for c, p in zip(cams, procs) if p.exitcode is not None and c not in got]
        if dead:
            for c in dead:
                p = procs[cams.index(c)]
                res.append({"camera": c, "error": f"camera process died (exit code {p.exitcode}) without a result"})
                print(f"[{c}] ERROR camera process died (exit code {p.exitcode}) -> stopping", flush=True)
            break
    failed = any(r.get("error") for r in res) or len(res) < len(cams)
    for p in procs:
        if failed and p.is_alive():
            p.terminate()
        p.join(10)
    for c in cams:
        if c not in {r["camera"] for r in res}:
            res.append({"camera": c, "error": "no result (stopped after another camera failed, or timed out)"})
    try:
        t = Path("/sys/class/thermal/thermal_zone0/temp")
        meta["cpu_temp_c_end"] = int(t.read_text()) / 1000 if t.exists() else None
        meta["loadavg_end"] = os.getloadavg()
    except Exception:                                           # noqa: BLE001
        pass
    meta["cameras"] = {r["camera"]: r.get("camera_info") for r in res}
    (out / "meta.json").write_text(json.dumps(meta, indent=1, default=str))
    summ = {r["camera"]: {k: v for k, v in r.items() if k != "camera_info"} for r in res}
    (out / "summary.json").write_text(json.dumps(summ, indent=1, default=str))
    for c, s in summ.items():
        if s.get("error") and "n_processed" not in s:
            print(f"[{c}] ERROR {s['error']}")
            continue
        f3 = lambda x, k=1e3: "-" if x is None else f"{x * k:.1f}"  # noqa: E731
        print(f"[{c}] processed {s['processed_rate_hz']} Hz of {s['captured_fps']} fps captured "
              f"(fraction {s['processed_fraction']}); detect p50/p95 {f3(s['detect_s_p50'])}/{f3(s['detect_s_p95'])} ms; "
              f"sensor->result p50/p95 {f3(s['latency_sensor_to_result_s_p50'])}/{f3(s['latency_sensor_to_result_s_p95'])} ms "
              f"(clock {s['latency_clock']})")
        for tid, t in s["tags"].items():
            print(f"     ID {tid}: in {t['detection_fraction_of_processed'] * 100:.1f}% of processed frames, "
                  f"margin median {t['decision_margin_median']:.1f} (p5 {t['decision_margin_p5']:.1f}), "
                  f"px median {t['px_mean_median']:.1f} (min {t['px_mean_min']:.1f})")
        if s.get("error"):
            print(f"     error: {s['error']}")
    print(f"wrote {out}")
    if failed:
        sys.exit(1)


if __name__ == "__main__":
    main()
