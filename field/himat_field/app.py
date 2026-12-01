#!/usr/bin/env python3
"""HiMAT field app (Raspberry Pi 4, no ROS). Same pure-Python core / handoff / transforms as the ROS version.

  cameras (one process each: capture + AprilTag, same settings as the sim)  ->  FieldLocalizer (PnP +
  himat_perception.transforms)  ->  HimatCore.update (himat_control.core, unchanged)  ->  pymavlink GUIDED
  velocity + yaw setpoints (frames identical to MAVROS setpoint_raw/local).

SAFETY (the project notes file): nothing is sent to a real vehicle unless --allow-commands is given, and that requires
Fahad's explicit approval in the session plus the parameter backup. Without it the app runs in OBSERVE mode:
cameras, detection, localization and the core run and are logged, but no mode change, arming, takeoff or
setpoint is sent (field phase (a): hover + detection logging under manual control). The only message OBSERVE can
send is SET_MESSAGE_INTERVAL for pose/attitude, and only if the SR2 stream rates deliver nothing (--stream-request
never disables it). The vehicle ids come from its heartbeat (field drone: system 13, component 1).

  # SITL test on the OMEN (Gazebo cameras over gz-transport, SITL on tcp 5760):
  python3 field/himat_field/app.py --mav tcp:127.0.0.1:5760 --source gz --world-dir <generated world> \
      --config src/himat_control/config/hard_switch.yaml --allow-commands --sitl --out data/field_app/<run>
  # Pi, observe only:
  python3 field/himat_field/app.py --mav /dev/ttyAMA0,921600 --source pi --world-dir <dir with layout.yaml +
      cameras.yaml> --calib-down <yaml> --calib-front <yaml> --config <controller yaml> --out ~/himat_runs/<run>

Phases: WAIT_FCU -> ARMING -> TAKEOFF -> CORE -> DONE (as himat_control.node, SITL). On the real drone
(--source pi) --allow-commands also requires --pilot-takeoff: the app never sets GUIDED, arms or takes off; the
pilot takes off and hovers at h_app, then switches to GUIDED: WAIT_FCU -> WAIT_GUIDED -> CORE -> DONE.
PILOT OVERRIDE (every command mode): from CORE on, any flight mode the app did not request (e.g. the pilot
switches to LOITER or LAND, or a failsafe changes the mode) latches phase OVERRIDE: the app sends nothing more
for the rest of the run and only logs. Logs: events.jsonl, obs.csv, state.csv, meta.json in --out.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import multiprocessing as mp
import os
import queue
import sys
import time
from pathlib import Path

import numpy as np
import yaml

FIELD = Path(__file__).resolve().parents[1]
REPO = FIELD.parent
sys.path.insert(0, str(FIELD))
for p in ("himat_control", "himat_perception"):
    sys.path.insert(0, str(REPO / "src" / p))

from himat_field.localizer import FieldLocalizer, cams_from_yaml  # noqa: E402
from himat_field.mav import MavLink, yaw_of_q  # noqa: E402
from himat_control.core import HimatCore, Params  # noqa: E402
from himat_control import handoff as H  # noqa: E402


# ---------------------------------------------------------------- camera workers
class DelayLine:
    """SITL test aid (pre-registered latency check 2026-11-29 23:41): hold each detection result until image time +
    target latency, WITHOUT blocking the detector (a release thread), so the detector rate is unchanged and results
    stay in order. target_s = 0 -> results pass straight through. Models the measured field sensor -> result
    latency (Pi 4: front ~75 ms, down ~120 ms)."""

    def __init__(self, put, target_s):
        import collections
        import threading
        self.put, self.target = put, float(target_s or 0.0)
        self.buf = collections.deque()
        self.cv = threading.Condition()
        self.closed = False
        if self.target > 0:
            self.th = threading.Thread(target=self._run, daemon=True)
            self.th.start()

    def submit(self, t_img, item):
        if self.target <= 0:
            self.put(item)
            return
        with self.cv:
            self.buf.append((t_img + self.target, item))
            self.cv.notify()

    def _run(self):
        while True:
            with self.cv:
                while not self.buf and not self.closed:
                    self.cv.wait(0.1)
                if self.closed and not self.buf:
                    return
                due, item = self.buf[0]
                wait = due - time.monotonic()
                if wait > 0:
                    self.cv.wait(wait)
                    continue
                self.buf.popleft()
            self.put(item)

    def close(self):
        with self.cv:
            self.closed = True
            self.cv.notify()


def camera_worker(cam, source, args, q, stop):
    """Capture + detect in its own process; puts (cam, t_img_monotonic, dets, info) on q."""
    from himat_field.apriltag_detect import TagDetector
    from himat_field import cameras as C
    try:
        if source == "gz":
            from himat_field.gz_camera import GzCamera
            src = GzCamera(args["gz_topic"][cam], args["gz_clock_topic"])
        elif cam == "down":
            src = C.open_camera("down", width=1456, height=1088, fps=args["fps"]["down"],
                                exposure_us=args.get("exposure_us"))
        else:
            src = C.open_camera("front", device=args["front_device"], width=960, height=600, fps=args["fps"]["front"])
        if source != "gz":
            frames0 = C.startup_check(src)                      # 2-D uint8 at the expected size, or fail now
        else:
            frames0 = None
        det = TagDetector(threads=args["threads"], decimate=args.get("decimate", 2.0),
                          refine_edges=args.get("refine_edges", True))
    except Exception as e:                                       # noqa: BLE001
        q.put((cam, None, None, {"error": repr(e)}))
        return
    clocks = C.clock_offsets()
    grab = C.LatestFrameGrabber(src)
    q.put((cam, None, None, {"info": src.info, "detector": det.info(), "startup_frames": frames0,
                             "rate_cap_hz": args.get("rate_hz"),
                             "sim_latency_target_ms": (args.get("latency_ms") or {}).get(cam, 0.0)}))
    seq = 0
    period = 1.0 / args["rate_hz"] if args.get("rate_hz") else 0.0
    t_next = time.monotonic()
    dl = DelayLine(q.put, (args.get("latency_ms") or {}).get(cam, 0.0) / 1000.0)
    while not stop.is_set():
        if period:                                             # detector rate cap (field default 15 Hz per camera)
            wait = t_next - time.monotonic()
            if wait > 0:
                time.sleep(wait)
            t_next = max(t_next + period, time.monotonic())
        f = grab.latest(seq, timeout=1.0)
        if f is None:
            if grab.error:
                q.put((cam, None, None, {"error": grab.error}))
                break
            continue
        seq = f.seq
        try:
            dets, dt = det.detect(f.gray)
        except Exception as e:                                 # noqa: BLE001  (reported, then the worker ends)
            q.put((cam, None, None, {"error": f"detect: {e!r}"}))
            break
        t_img = image_time_monotonic(f, clocks, source)
        dl.submit(t_img, (cam, t_img, [{"id": d["id"], "corners": d["corners"], "decision_margin": d["decision_margin"],
                                        "px_mean": d["px_mean"]} for d in dets], {"detect_s": dt, "seq": f.seq}))
    dl.close()
    grab.stop()


def image_time_monotonic(f, clocks, source):
    """Image time on the app clock (time.monotonic). gz: GzCamera already maps sim time; Pi: driver timestamp
    if it is on MONOTONIC/BOOTTIME (checked: < 1 s old), else receipt time."""
    now = time.monotonic_ns()
    if f.t_sensor_ns:
        for off in (0, clocks.get("boottime_minus_monotonic_ns", 0)):
            t = f.t_sensor_ns - off
            if 0 <= now - t < 1e9:
                return t * 1e-9
    return f.t_recv_ns * 1e-9


# ---------------------------------------------------------------- calibration
CAPTURE_PX = {"down": (1456, 1088), "front": (960, 600)}


def load_calibrations(a, cams_yaml):
    """Real-lens K, D per camera for the localizer.
    source gz: none (Gazebo renders the distortion-free pinhole in cameras.yaml, D = 0).
    source pi: --calib-<cam> file if given, else cameras.yaml real_lens (calibration at the capture size, written by
    the world generator from sim/config/calib/). The calibration size must equal the capture size. Refuses to run
    on real images without a calibration (the rendered pinhole K would be wrong for the real lens)."""
    out = {}
    for name, pth in (("down", a.calib_down), ("front", a.calib_front)):
        if pth:
            c = yaml.safe_load(open(pth))
            K, D, wh, src = c["K"], c["D"], (c["width"], c["height"]), str(pth)
        elif a.source == "pi" and (cams_yaml[name].get("real_lens") or {}).get("calib_K"):
            rl = cams_yaml[name]["real_lens"]
            K, D, wh, src = rl["calib_K"], rl["calib_D"], (cams_yaml[name]["width"], cams_yaml[name]["height"]), \
                "cameras.yaml real_lens"
        elif a.source == "pi":
            raise SystemExit(f"{name}: no calibration (--calib-{name} or cameras.yaml real_lens); refusing to run")
        else:
            continue
        if a.source == "pi" and tuple(wh) != CAPTURE_PX[name]:
            raise SystemExit(f"{name}: calibration is {wh[0]}x{wh[1]}, capture is {CAPTURE_PX[name][0]}x{CAPTURE_PX[name][1]}")
        out[name] = {"K": K, "D": D, "source": src}
    return out


# ---------------------------------------------------------------- GCS text cue
class GcsText:
    """Short STATUSTEXT cues for the pilot / GCS operator (FS-i6X cannot show altitude), opt-in with --gcs-text.
    Pure logic (unit-tested); at most one message per second, repeats the 'alt low' cue every 5 s while it holds:
      armed, waiting, below 0.95 h_app   -> "HiMAT waiting: alt low 2.7/3.8 m"   (INFO)
      armed, waiting, at h_app, not GUIDED -> "HiMAT ready: SwC to Guided"     (INFO, once per entry)
      phase CORE                         -> "HiMAT active"                     (NOTICE, once)
      phase OVERRIDE                     -> "HiMAT OVERRIDE (LOITER)"          (WARNING, once)"""
    INFO, NOTICE, WARNING = 6, 5, 4

    def __init__(self, h_app, repeat_s=5.0, min_gap_s=1.0):
        self.h_min = 0.95 * h_app
        self.repeat_s, self.min_gap_s = repeat_s, min_gap_s
        self.last_key, self.last_t, self.last_any = None, -1e9, -1e9

    def update(self, t, phase, armed, mode, h, guidance=True):
        if phase in ("WAIT_GUIDED",) and armed and h is None:
            key, msg, sev, rep = "noref", "HiMAT: no ground ref, restart app disarmed", self.WARNING, True
        elif phase in ("WAIT_GUIDED",) and armed and h is not None:
            if h < self.h_min:
                key, msg, sev, rep = "low", f"HiMAT waiting: alt low {h:.1f}/{self.h_min:.1f} m", self.INFO, True
            elif not guidance:
                key, msg, sev, rep = "noguid", "HiMAT waiting: guidance tag not in view", self.INFO, True
            elif mode != "GUIDED":
                key, msg, sev, rep = "ready", "HiMAT ready: SwC to Guided", self.INFO, False
            else:
                return None
        elif phase == "CORE":
            key, msg, sev, rep = "active", "HiMAT active", self.NOTICE, False
        elif phase == "OVERRIDE":
            key, msg, sev, rep = "override", f"HiMAT OVERRIDE ({mode})", self.WARNING, False
        else:
            return None
        if t - self.last_any < self.min_gap_s:
            return None
        if key == self.last_key and not (rep and t - self.last_t >= self.repeat_s):
            return None
        self.last_key, self.last_t, self.last_any = key, t, t
        return msg, sev


# ---------------------------------------------------------------- app
class App:
    def __init__(self, a):
        self.a = a
        wd = Path(a.world_dir)
        self.layout = yaml.safe_load(open(wd / "layout.yaml"))
        cams_yaml = yaml.safe_load(open(wd / "cameras.yaml"))
        calib = load_calibrations(a, cams_yaml)
        self.calib = calib
        self.cams_yaml = cams_yaml
        sizes = {int(self.layout["guidance"]["id"]): float(self.layout["guidance"]["black_edge_m"]),
                 int(self.layout["landing"]["id"]): float(self.layout["landing"]["black_edge_m"])}
        self.loc = FieldLocalizer(cams_from_yaml(cams_yaml, calib), sizes)
        cfg = yaml.safe_load(open(a.config))
        self.cfg = cfg
        P = Params(**{k: (tuple(v) if isinstance(v, list) else v) for k, v in cfg.get("params", {}).items()})
        if getattr(a, "tracked_descent", False):        # --tracked-descent (pre-registered amendment 2026-11-29)
            P.tracked_descent = True
        self.P = P
        self.variant = cfg.get("variant", "hard_switch")
        self.core = HimatCore(P, self.layout, H.make(cfg.get("handoff", "hard_switch"), **cfg.get("handoff_params", {})),
                              variant=self.variant)
        self.out = Path(a.out)
        self.out.mkdir(parents=True, exist_ok=True)
        self.ev_f = open(self.out / "events.jsonl", "a")
        self.obs_f = open(self.out / "obs.csv", "w", newline="")
        self.obs_w = None
        self.st_f = open(self.out / "state.csv", "w", newline="")
        self.st_w = csv.writer(self.st_f)
        self.st_w.writerow(["t", "phase", "state", "x", "y", "z", "vx", "vy", "vz", "yaw_cmd", "h", "err_est"])
        self.mav = MavLink(a.mav)
        self.mav.pose_cbs.append(lambda t, p, q: self._pose(t, p, q))
        self.pos = self.q = None
        # Height reference (fix 2026-11-30, field finding): on the real drone LOCAL_POSITION_NED z is NOT ~0 on the
        # ground (EKF origin altitude vs baro: +7.1 / +10.2 m at the two arms on 2026-11-30, drifting). Every height
        # gate therefore uses z relative to the ground z, sampled while DISARMED (z_ground). With no ground sample
        # (app started after arming) the app never hands over. Hand-over additionally needs a fresh front sighting of
        # the guidance tag, so SEARCH never runs on the EKF height alone.
        self.z_ground = None
        self.t_guid_front = None
        self.obs_buf = []
        self.phase = "WAIT_FCU"
        self.t_phase = time.monotonic()
        self.n_events = 0
        self.requested_mode = None                  # last mode the app itself asked for (override detection)
        self.cam_failed = {}
        self.gcs = GcsText(self.P.h_app) if getattr(a, "gcs_text", False) else None
        self.sim_clock = None                       # SITL tests: (sim time, monotonic) of the latest gz /clock
        if a.source == "gz":
            from gz.transport13 import Node as GzNode
            from gz.msgs10.clock_pb2 import Clock
            self._gz = GzNode()
            self._gz.subscribe(Clock, a.gz_clock_topic, lambda m: setattr(
                self, "sim_clock", (m.sim.sec + 1e-9 * m.sim.nsec, time.monotonic())))

    def _pose(self, t, p, q):
        off = float(getattr(self.a, "sim_z_offset", 0.0) or 0.0)      # SITL TEST ONLY: EKF-origin offset as on the drone
        if off:
            p = np.asarray(p, float) + np.array([0.0, 0.0, off])
        self.pos, self.q = np.asarray(p), q
        if not getattr(getattr(self, "mav", None), "armed", False) and not self.ever_armed():
            self.z_ground = float(self.pos[2])              # last z on the ground before the first arm
        self.loc.add_pose(t, p, q)

    def ever_armed(self):
        if getattr(getattr(self, "mav", None), "armed", False):
            self._armed_seen = True
        return getattr(self, "_armed_seen", False)

    def h_rel(self):
        """Height of base_link above its take-off ground level from the EKF (None without a ground sample)."""
        if self.pos is None or self.z_ground is None:
            return None
        return float(self.pos[2]) - self.z_ground

    def at_h_app(self):
        h = self.h_rel()
        return h is not None and h >= 0.95 * self.P.h_app

    def guidance_fresh(self, t, max_age=0.5):
        return self.t_guid_front is not None and t - self.t_guid_front <= max_age

    def emit(self, d):
        d = dict(d)
        now = time.monotonic()
        d.setdefault("t_app", round(now, 4))
        if self.sim_clock is not None:              # SITL: sim time at emission (maps app-clock 't' to sim time)
            d["t_sim"] = round(self.sim_clock[0] + (now - self.sim_clock[1]), 4)
        self.ev_f.write(json.dumps(d, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o)) + "\n")
        self.ev_f.flush()

    def flush_events(self):
        while self.n_events < len(self.core.events):
            self.emit(self.core.events[self.n_events])
            self.n_events += 1

    def log_obs(self, obs):
        for o in obs:
            row = {k: (json.dumps(v) if isinstance(v, list) else v) for k, v in o.items()}
            if self.obs_w is None:
                self.obs_w = csv.DictWriter(self.obs_f, fieldnames=list(row.keys()))
                self.obs_w.writeheader()
            self.obs_w.writerow(row)

    def worker_args(self):
        """Detector settings for both camera workers. They come ONLY from the command line (field defaults decimate 2,
        2 threads, refine on, 15 Hz cap); the `detector` block in layout.yaml is informational (sim apriltag_ros)."""
        a = self.a
        return {"threads": int(getattr(a, "threads", 2)), "decimate": float(getattr(a, "decimate", 2.0)),
                "refine_edges": not getattr(a, "no_refine_edges", False),
                "rate_hz": float(getattr(a, "det_rate_hz", 15.0))}

    def announce_detector(self):
        """Print (and log) the detector settings actually used; warn if layout.yaml's block says otherwise."""
        w = self.worker_args()
        line = (f"HiMAT detector (both cameras): decimate {w['decimate']:g}, threads {w['threads']}, "
                f"refine_edges {'on' if w['refine_edges'] else 'off'}, rate cap {w['rate_hz']:g} Hz per camera")
        print(line, flush=True)
        lf, ld = getattr(self.a, "sim_latency_ms_front", 0) or 0, getattr(self.a, "sim_latency_ms_down", 0) or 0
        if lf or ld:
            print(f"  TEST AID: detections held to image time + {lf:g} ms (front) / {ld:g} ms (down)", flush=True)
        lay = self.layout.get("detector") or {}
        diff = {c: v for c, v in lay.items() if isinstance(v, dict) and
                (float(v.get("decimate", w["decimate"])) != w["decimate"] or int(v.get("threads", w["threads"])) != w["threads"])}
        if diff:
            print(f"  note: layout.yaml detector block {diff} differs and is NOT used (command-line settings win)",
                  flush=True)
        self.emit({"event": "detector_settings", **w, "layout_detector_block": lay, "layout_block_differs": bool(diff)})
        return w

    def camera_failed(self, cam, why):
        """Before CORE: a camera that fails (start-up check, detector error, dead process) ends the run, so the app
        never hands over on one camera. In CORE: logged; to the controller it looks like lost tags (LOST_LANDING /
        BACKOFF / ABORT logic) and the pilot override works as always."""
        self.cam_failed[cam] = why
        self.emit({"event": "camera_failed", "camera": cam, "why": why, "phase": self.phase})
        if self.phase in ("WAIT_FCU", "WAIT_GUIDED", "OBSERVE", "ARMING", "TAKEOFF"):
            self.emit({"event": "app_abort", "why": f"{cam} camera failed before CORE: {why}"})
            self.phase = "DONE"

    def ensure_streams(self, wait_s=3.0):
        """Stream rates: primary path = the port's SRx parameters (field: SR2_POSITION 25 -> LOCAL_POSITION_NED +
        GLOBAL_POSITION_INT, SR2_EXTRA1 25 -> ATTITUDE, set by Fahad 2026-11-29). Fallback: if pose / attitude do not
        arrive within wait_s, request them for this link with SET_MESSAGE_INTERVAL (not a parameter; until reboot).
        SITL: always requested (SITL SERIAL2 has no SR rates), 50 Hz as in every earlier SITL run. Returns the event."""
        a = self.a
        hz = getattr(a, "stream_hz", None) or (50.0 if getattr(a, "sitl", False) else 25.0)
        if getattr(a, "sitl", False):
            self.mav.request_streams(hz, hz)
            ev = {"event": "stream_request", "hz": hz, "why": "sitl"}
        else:
            t_s = time.monotonic() + wait_s
            while (self.mav.pos_ned is None or self.mav.att is None) and time.monotonic() < t_s:
                time.sleep(0.05)
            if self.mav.pos_ned is not None and self.mav.att is not None:
                ev = {"event": "streams_ok", "source": "SR2 parameters"}
            elif getattr(a, "stream_request", "fallback") == "fallback":
                self.mav.request_streams(hz, hz)
                ev = {"event": "stream_request", "hz": hz,
                      "why": f"no LOCAL_POSITION_NED/ATTITUDE in {wait_s:g} s (SR2 rates not set?)"}
            else:
                ev = {"event": "no_streams", "why": "SR2 rates not set and --stream-request never"}
        self.emit(ev)
        return ev

    def commands(self):
        return self.a.allow_commands and self.phase != "OVERRIDE"

    def request_mode(self, mode):
        self.requested_mode = mode
        self.mav.set_mode(mode)

    def check_override(self, t):
        """From CORE on: a mode the app did not request (pilot switch, failsafe) -> OVERRIDE, latched."""
        mode = self.mav.mode
        if mode is None or mode == "GUIDED" or mode == self.requested_mode:
            return False
        self.phase = "OVERRIDE"
        self.core._event(t, "pilot_override", mode=mode, state=self.core.state,
                         vehicle_local=None if self.pos is None else self.pos.tolist())
        self.flush_events()
        self.emit({"event": "phase", "phase": "OVERRIDE", "t": t, "mode": mode})
        return True

    def run(self):
        a = self.a
        self.mav.start()
        if not self.mav.wait_target(90):
            self.emit({"event": "no_fcu", "why": "no vehicle heartbeat"})
            return 2
        self.emit({"event": "fcu", "target_system": self.mav.target[0], "target_component": self.mav.target[1],
                   "source": list(self.mav.source)})
        self.ensure_streams()
        if not self.mav.wait_ready(90):
            miss = [k for k, v in (("LOCAL_POSITION_NED", self.mav.pos_ned), ("ATTITUDE", self.mav.att),
                                   ("HEARTBEAT mode", self.mav.mode)) if v is None]
            why = (f"no {', '.join(miss)} from system {self.mav.target[0]} within 90 s"
                   + (" (LOCAL_POSITION_NED needs an EKF origin: GPS 3D fix, e.g. by a window or outdoors)"
                      if "LOCAL_POSITION_NED" in miss else ""))
            print(f"HiMAT: {why}", flush=True)
            self.emit({"event": "no_fcu", "why": why, "rx_rates_hz": self.mav.rx_rates()})
            return 2
        print(f"HiMAT: vehicle sys {self.mav.target[0]} comp {self.mav.target[1]}, mode {self.mav.mode}, "
              f"armed {self.mav.armed}; pose and attitude streaming", flush=True)
        self.announce_detector()
        ctx = mp.get_context("spawn")
        q, stop = ctx.Queue(maxsize=200), ctx.Event()
        wargs = self.worker_args()
        wargs.update({"fps": {"down": a.fps_down, "front": a.fps_front},
                 "gz_topic": {c: self.cams_yaml[c]["image_topic"] for c in ("down", "front")},   # gz = ROS name
                 "gz_clock_topic": a.gz_clock_topic, "exposure_us": a.exposure_us,
                 "front_device": getattr(a, "front_device", "auto"),
                 "latency_ms": {"front": a.sim_latency_ms_front, "down": a.sim_latency_ms_down}})
        procs = [ctx.Process(target=camera_worker, args=(c, a.source, wargs, q, stop), daemon=True)
                 for c in ("down", "front")]
        for p in procs:
            p.start()
        self.emit({"event": "app_start", "variant": self.variant, "allow_commands": self.commands(),
                   "tracked_descent": bool(self.P.tracked_descent),
                   "calibration": {k: v["source"] for k, v in self.calib.items()},
                   "params": self.P.__dict__ | {"handoff_cameras": list(self.P.handoff_cameras)}})
        t_end = time.monotonic() + a.max_s
        next_tick = time.monotonic()
        try:
            while time.monotonic() < t_end and self.phase != "DONE":
                # drain detections
                try:
                    while True:
                        cam, t_img, dets, info = q.get(timeout=0.002)
                        if dets is None:
                            self.emit({"event": "camera", "camera": cam, **info})
                            if "detector" in info:              # what the camera process actually built
                                st = info["detector"].get("settings", {})
                                print(f"[{cam}] detector running: {info['detector'].get('backend')}, decimate "
                                      f"{st.get('decimate')}, threads {st.get('threads')}, refine_edges "
                                      f"{st.get('refine_edges')}, rate cap {info.get('rate_cap_hz')} Hz", flush=True)
                            if "error" in info:
                                self.camera_failed(cam, info["error"])
                            continue
                        obs = self.loc.observe(cam, t_img, dets)
                        lat = round(time.monotonic() - t_img, 4)       # image time -> arrival in the app
                        for o in obs:
                            o["latency_s"] = lat
                        self.log_obs(obs)
                        self.note_obs(obs)
                        self.obs_buf += obs
                except queue.Empty:
                    pass
                for c, p in zip(("down", "front"), procs):     # a worker that died without a message
                    if p.exitcode is not None and c not in self.cam_failed:
                        self.camera_failed(c, f"camera process exited with code {p.exitcode}")
                if self.phase == "DONE":
                    break
                now = time.monotonic()
                if now >= next_tick:
                    next_tick = now + 0.05                          # 20 Hz, as the ROS node
                    self.tick(now)
        finally:
            stop.set()
            for p in procs:
                p.join(3)
            self.flush_events()
            self.emit({"event": "app_stop", "phase": self.phase, "state": self.core.state,
                       "rx_rates_hz": self.mav.rx_rates() if hasattr(self.mav, "rx_rates") else None})
            for f in (self.ev_f, self.obs_f, self.st_f):
                f.close()
        return 0

    def note_obs(self, obs):
        gid = int(self.layout["guidance"]["id"])
        for o in obs:
            if o["camera"] == "front" and int(o["tag_id"]) == gid:
                self.t_guid_front = max(self.t_guid_front or -1e18, float(o["t"]))

    def start_core(self, t):
        self.core.start(t, self.pos, yaw_of_q(self.q), z_ground=self.z_ground)

    def tick(self, t):
        if self.ever_armed() and not getattr(self, "_zg_printed", False):
            self._zg_printed = True
            zg = "NONE (app started after arming: no hand-over this run)" if self.z_ground is None else \
                f"{self.z_ground:.2f} m (EKF local z on the ground, frozen at arming)"
            print(f"HiMAT: armed; ground reference {zg}", flush=True)
            self.emit({"event": "ground_reference", "t": t, "z_ground": self.z_ground})
        ph = self.phase
        self._tick(t)
        if self.phase != ph:
            h = self.h_rel()
            print(f"HiMAT: phase {ph} -> {self.phase}" + ("" if h is None else f" (height above ground {h:.1f} m)"),
                  flush=True)
        if self.gcs is not None and self.a.allow_commands and self.pos is not None:
            out = self.gcs.update(t, self.phase, self.mav.armed, self.mav.mode, self.h_rel(),
                                  guidance=self.guidance_fresh(t))
            if out is not None:
                print(f"HiMAT GCS: {out[0]}", flush=True)
                self.mav.send_statustext(*out)
                self.emit({"event": "gcs_text", "t": t, "text": out[0], "severity": out[1]})

    def _tick(self, t):
        m = self.mav
        if self.phase == "WAIT_FCU":
            if self.pos is not None:
                nxt = "OBSERVE" if not self.commands() else ("WAIT_GUIDED" if self.a.pilot_takeoff else "ARMING")
                self.phase, self.t_phase = nxt, t
                self.emit({"event": "phase", "phase": self.phase, "t": t})
        elif self.phase == "OBSERVE":                               # field (a): no commands at all
            if self.core.state is None and self.pos is not None and self.at_h_app():
                self.start_core(t)
            if self.core.state is not None:
                obs, self.obs_buf = self.obs_buf, []
                self.core.update(t, self.pos, obs)                  # computed + logged, never sent
                self.log_state(t)
                self.flush_events()
            else:
                self.obs_buf = []
        elif self.phase == "OVERRIDE":                              # pilot has the vehicle: log only
            self.obs_buf = []
            self.log_state(t)
            if not m.armed:
                self.emit({"event": "disarmed", "t": t})
                self.phase = "DONE"
        elif self.phase == "WAIT_GUIDED":                           # real drone: pilot takes off and hands over
            self.obs_buf = []
            if m.armed and m.mode == "GUIDED" and self.at_h_app() and self.guidance_fresh(t):
                self.start_core(t)
                self.phase = "CORE"
                self.emit({"event": "phase", "phase": "CORE", "t": t, "handover": "pilot", "h_rel": self.h_rel(),
                           "z_ground": self.z_ground})
        elif self.phase == "ARMING":
            if m.armed:
                m.takeoff(self.P.h_app)
                self.phase, self.t_phase = "TAKEOFF", t
                self.emit({"event": "phase", "phase": "TAKEOFF", "t": t})
            elif t - self.t_phase > 1.0:
                if m.mode != "GUIDED":
                    self.request_mode("GUIDED")
                else:
                    m.arm()
                self.t_phase = t
        elif self.phase == "TAKEOFF":
            self.obs_buf = []
            if self.at_h_app():
                self.start_core(t)
                self.phase = "CORE"
                self.emit({"event": "phase", "phase": "CORE", "t": t, "h_rel": self.h_rel(), "z_ground": self.z_ground})
            elif t - self.t_phase > 60:
                self.emit({"event": "takeoff_timeout", "t": t})
                self.phase = "DONE"
        elif self.phase == "CORE":
            if self.check_override(t):
                return
            obs, self.obs_buf = self.obs_buf, []
            if not m.armed and self.core.state in ("LAND", "ABORT"):
                self.core.on_disarmed(t)
                self.flush_events()
                self.emit({"event": "disarmed", "t": t})
                self.phase = "DONE"
                return
            if self.core.state in ("LAND", "ABORT", "DONE"):
                want = "LAND" if self.core.state == "LAND" else self.P.abort_mode
                if self.core.state != "DONE" and m.mode != want and t - self.t_phase > 1.0:
                    self.request_mode(want)
                    self.t_phase = t
                self.core.ingest(obs)
                self.log_state(t)
                self.flush_events()
                return
            cmd = self.core.update(t, self.pos, obs)
            if cmd.mode_request:
                if cmd.zero_first:                 # tracked-descent exit: stop horizontal/vertical motion first
                    m.send_vel_yaw(np.zeros(3), cmd.yaw)
                self.request_mode(cmd.mode_request)
                self.core._event(t, "mode_request", mode=cmd.mode_request, vehicle_local=self.pos.tolist())
            else:
                m.send_vel_yaw(cmd.vel, cmd.yaw)
            self.log_state(t, cmd)
            self.flush_events()

    def log_state(self, t, cmd=None):
        s = self.core.status or {}
        v = cmd.vel if cmd is not None and cmd.vel is not None else [math.nan] * 3
        self.st_w.writerow([round(t, 4), self.phase, self.core.state, *np.round(self.pos, 4), *np.round(v, 4),
                            None if cmd is None else round(float(cmd.yaw), 4), round(float(s.get("h", math.nan)), 4),
                            round(float(s.get("horiz_err_est", math.nan)), 4)])


def build_parser():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mav", default="/dev/ttyAMA0,115200",
                    help="MAVLink link (default: Pi PL011 UART to TELEM2 at 115200, measured 2026-11-29)")
    ap.add_argument("--source", choices=["pi", "gz"], default="pi")
    ap.add_argument("--world-dir", required=True, help="folder with layout.yaml + cameras.yaml")
    ap.add_argument("--calib-down", help="calibration yaml (default on the Pi: cameras.yaml real_lens)")
    ap.add_argument("--calib-front", help="calibration yaml (default on the Pi: cameras.yaml real_lens)")
    ap.add_argument("--front-device", default="auto",
                    help="B0495 device: /dev/v4l/by-id/<name> or auto (stable path; /dev/videoN can change on reboot)")
    ap.add_argument("--config", required=True, help="controller yaml (same files as the ROS version)")
    ap.add_argument("--threads", type=int, default=2, help="detector threads per camera (field default 2)")
    ap.add_argument("--decimate", type=float,
                    default=float(os.environ["HIMAT_DECIMATE"]) if os.environ.get("HIMAT_DECIMATE") else 2.0,
                    help="AprilTag quad_decimate (field default 2, Pi 4 bench 2026-11-29; sim campaign used 1)")
    ap.add_argument("--no-refine-edges", action="store_true", help="refine_edges is ON by default")
    ap.add_argument("--sim-latency-ms-front", type=float,
                    default=float(os.environ.get("HIMAT_LAT_FRONT_MS", "0") or 0),
                    help="TEST AID (SITL): hold front detections until image time + this [ms] (env HIMAT_LAT_FRONT_MS)")
    ap.add_argument("--sim-latency-ms-down", type=float,
                    default=float(os.environ.get("HIMAT_LAT_DOWN_MS", "0") or 0),
                    help="TEST AID (SITL): hold down detections until image time + this [ms] (env HIMAT_LAT_DOWN_MS)")
    ap.add_argument("--det-rate-hz", type=float, default=15.0,
                    help="cap on the detector rate per camera (field default 15 Hz = sim campaign profile; 0 = off)")
    ap.add_argument("--fps-down", type=float, default=30.0)
    ap.add_argument("--fps-front", type=float, default=30.0)
    ap.add_argument("--exposure-us", type=int)
    ap.add_argument("--gz-clock-topic", default="/clock")
    ap.add_argument("--allow-commands", action="store_true",
                    help="send mode/arm/takeoff/setpoints. REAL DRONE: only with Fahad's approval + param backup")
    ap.add_argument("--pilot-takeoff", action="store_true",
                    help="never arm/take off: start when the pilot switches to GUIDED at h_app (required on the Pi)")
    ap.add_argument("--sitl", action="store_true", help="SITL: always request MAVLink streams (50 Hz)")
    ap.add_argument("--stream-request", choices=["fallback", "never"], default="fallback",
                    help="real drone: request pose/attitude with SET_MESSAGE_INTERVAL only if the SR2 rates deliver "
                         "nothing within 3 s (fallback, default) or never")
    ap.add_argument("--stream-hz", type=float,
                    default=float(os.environ["HIMAT_STREAM_HZ"]) if os.environ.get("HIMAT_STREAM_HZ") else None,
                    help="requested rate (default 25 Hz real, 50 Hz SITL; env HIMAT_STREAM_HZ for SITL batches)")
    ap.add_argument("--tracked-descent", action="store_true", default=os.environ.get("HIMAT_TRACKED_DESCENT") == "1",
                    help="below h_land keep descending at 0.5 m/s with tag-track horizontal correction (<= 0.15 m/s), "
                         "hand over to LAND at 0.30 m or 2.0 s after the last landing-tag sighting (OFF by default)")
    ap.add_argument("--gcs-text", action="store_true", default=os.environ.get("HIMAT_GCS_TEXT") == "1",
                    help="command mode: send short STATUSTEXT cues to the GCS (waiting: alt low / ready / active / OVERRIDE)")
    ap.add_argument("--sim-z-offset", type=float, default=float(os.environ.get("HIMAT_SIM_Z_OFFSET", "0") or 0),
                    help="SITL TEST ONLY: add this to every pose z (reproduces the field EKF-origin offset of "
                         "LOCAL_POSITION_NED z, 7-10 m on 2026-11-30). Refused with --source pi.")
    ap.add_argument("--max-s", type=float, default=300.0)
    ap.add_argument("--out", required=True)
    return ap


def main():
    ap = build_parser()
    a = ap.parse_args()
    if a.source == "pi" and (a.sim_latency_ms_front or a.sim_latency_ms_down):
        ap.error("--sim-latency-ms-* is a SITL test aid; refused with --source pi")
    if a.source == "pi" and a.sim_z_offset:
        ap.error("--sim-z-offset is a SITL test option (refused with --source pi)")
    if a.allow_commands and a.source == "pi" and not a.pilot_takeoff:
        ap.error("--allow-commands on the real drone requires --pilot-takeoff (the app never arms a real vehicle)")
    (Path(a.out)).mkdir(parents=True, exist_ok=True)
    (Path(a.out) / "meta.json").write_text(json.dumps({"label": "field" if a.source == "pi" else "ArduPilot-SITL",
                                                        "args": vars(a), "time_local": time.strftime("%F %T")},
                                                       indent=1))
    sys.exit(App(a).run())


if __name__ == "__main__":
    main()
