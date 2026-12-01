"""Camera sources for the Pi tools and the field app (no ROS). Label: bench / field.

  DownCamera   Arducam B0445 (IMX296, CSI) via picamera2; native 1456x1088 (measured 2026-11-27), YUV420 main
               stream, grey = Y plane.
  FrontCamera  Arducam B0495 (AR0234, USB3) via OpenCV V4L2, YUYV only (measured: 1920x1200 @ 50/30/15,
               960x600 @ 80/60/30/15 fps); grey = Y channel of the raw YUYV buffer when available.
  DirSource    replays PNG/JPG files from a directory (tests on the OMEN, offline re-runs).

Every source returns Frame(gray, t_sensor_ns, t_recv_ns, seq, meta). t_recv_ns is time.monotonic_ns() when the
frame reached Python. t_sensor_ns is the driver's timestamp (picamera2 SensorTimestamp; V4L2 buffer timestamp
via CAP_PROP_POS_MSEC), or None; its clock is reported by clock_offsets() so latency can be checked, not assumed.
"""
from __future__ import annotations

import glob
import os
import threading
import time
from dataclasses import dataclass, field

import cv2
import numpy as np


@dataclass
class Frame:
    gray: np.ndarray
    t_sensor_ns: int | None
    t_recv_ns: int
    seq: int
    meta: dict = field(default_factory=dict)


def clock_offsets():
    """BOOTTIME - MONOTONIC and REALTIME - MONOTONIC [ns] (to interpret driver timestamps)."""
    mono = time.monotonic_ns()
    out = {"monotonic_ns": mono}
    if hasattr(time, "CLOCK_BOOTTIME"):
        out["boottime_minus_monotonic_ns"] = time.clock_gettime_ns(time.CLOCK_BOOTTIME) - mono
    out["realtime_minus_monotonic_ns"] = time.time_ns() - mono
    return out


def check_frame(gray, width, height, name="camera"):
    """Start-up / per-frame check: the detector needs a 2-D uint8 grey image of exactly the configured size
    (2026-11-29 Pi bug: libcamera silently gave 640x480 XBGR8888, a 3-D array). Raises RuntimeError otherwise."""
    if not isinstance(gray, np.ndarray) or gray.ndim != 2 or gray.dtype != np.uint8 or gray.shape != (height, width):
        desc = (f"{type(gray).__name__} shape {getattr(gray, 'shape', None)} dtype {getattr(gray, 'dtype', None)}")
        raise RuntimeError(f"{name}: frame is {desc}, expected 2-D uint8 {width}x{height}")
    return gray


def startup_check(src, n=3, timeout_s=5.0):
    """Read up to n frames right after opening and check them (check_frame). Returns the frame info dicts.
    Raises RuntimeError with the reason, so a camera process fails at start instead of in the detector."""
    t_end = time.monotonic() + timeout_s
    out = []
    for _ in range(n):
        if time.monotonic() > t_end:
            raise RuntimeError(f"{src.name}: no frame within {timeout_s} s")
        f = src.read()
        check_frame(f.gray, src.width, src.height, src.name)
        out.append({"seq": f.seq, "shape": list(f.gray.shape), "dtype": str(f.gray.dtype)})
    return out


class DownCamera:
    """B0445 / IMX296 through picamera2: main stream 1456x1088 YUV420 (the IMX296 has one sensor mode, 1456x1088, so
    this is the full sensor). Grey = Y plane [:1088, :1456].

    Exactly ONE configure() and start() WITHOUT arguments (Fahad's working capture sequence, 2026-11-29). Nothing else
    may touch the configuration: in particular the Picamera2.sensor_modes property is NOT read, because reading it
    re-configures the camera to probe the modes (it left picamera2's default 640x480 XBGR8888 preview configuration
    active on the Pi, 2026-11-29). The applied configuration is read back and checked, the first frame's ScalerCrop
    must be the full sensor, and every frame is checked (check_frame)."""
    name = "down"

    def __init__(self, width=1456, height=1088, fps=60.0, exposure_us=None, gain=None, camera_num=0):
        from picamera2 import Picamera2                      # Pi only
        self.cam = Picamera2(camera_num)
        props = dict(self.cam.camera_properties)             # plain property, no configure
        full = tuple(props.get("PixelArraySize", (width, height)))
        if full != (width, height):
            raise RuntimeError(f"down: sensor PixelArraySize {full} != requested {width}x{height} (full sensor)")
        controls = {"FrameRate": float(fps)}
        if exposure_us:
            controls.update({"AeEnable": False, "ExposureTime": int(exposure_us)})
        if gain:
            controls.update({"AnalogueGain": float(gain)})
        cfg = self.cam.create_video_configuration(main={"size": (width, height), "format": "YUV420"},
                                                  controls=controls, buffer_count=4)
        self.cam.configure(cfg)                              # the only configure()
        applied = self.cam.camera_configuration()
        m = applied.get("main", {})
        if tuple(m.get("size", ())) != (width, height) or m.get("format") != "YUV420":
            raise RuntimeError(f"down: libcamera applied main {m.get('size')} {m.get('format')}, "
                               f"requested {width}x{height} YUV420")
        self.width, self.height = width, height
        self.full = full
        self.info = {"camera": "down", "driver": "picamera2/libcamera", "requested": [width, height, fps],
                     "applied_main": [list(m.get("size", ())), m.get("format")],
                     "applied_sensor": str(applied.get("sensor")), "applied_raw": str(applied.get("raw")),
                     "sensor_full": list(full), "configuration": str(applied),
                     "controls": {k: str(v) for k, v in controls.items()},
                     "camera_properties": {k: str(v) for k, v in props.items()}}
        self.cam.start()                                     # no arguments: keeps the configuration above
        self.seq = 0

    def read(self):
        # one request = one frame: the array and ITS SensorTimestamp
        req = self.cam.capture_request()
        try:
            arr = req.make_array("main")
            md = req.get_metadata()
        finally:
            req.release()
        t = time.monotonic_ns()
        self.seq += 1
        if arr.ndim != 2 or arr.shape[0] < self.height or arr.shape[1] < self.width:
            raise RuntimeError(f"down: main stream array {arr.shape} {arr.dtype} is not YUV420 {self.width}x{self.height}")
        crop = md.get("ScalerCrop")
        if self.seq == 1 and crop is not None and tuple(crop)[2:] != self.full:
            raise RuntimeError(f"down: ScalerCrop {crop} is not the full sensor {self.full}")
        gray = check_frame(np.ascontiguousarray(arr[: self.height, : self.width]), self.width, self.height, "down")
        return Frame(gray, md.get("SensorTimestamp"), t, self.seq,
                     {"exposure_us": md.get("ExposureTime"), "gain": md.get("AnalogueGain"),
                      "frame_duration_us": md.get("FrameDuration"), "scaler_crop": crop})

    def close(self):
        self.cam.stop()
        self.cam.close()


FRONT_HINTS = ("arducam", "b0495", "ar0234")


def resolve_front_device(device="auto"):
    """Stable path of the B0495 (USB): /dev/v4l/by-id/...-video-index0. The /dev/videoN number can change between
    boots (it moved from video0 to video1 on 2026-11-29). device = an explicit path, or "auto": the single
    by-id capture node (preferring names with Arducam/B0495/AR0234). Raises with the candidates if ambiguous."""
    if device != "auto":
        return device
    cands = sorted(glob.glob("/dev/v4l/by-id/*-video-index0"))
    pref = [c for c in cands if any(h in os.path.basename(c).lower() for h in FRONT_HINTS)]
    pick = pref if pref else cands
    if len(pick) != 1:
        raise RuntimeError(f"front camera: cannot choose a /dev/v4l/by-id device automatically: {cands or 'none found'}; "
                           "pass --front-device /dev/v4l/by-id/<name>")
    return pick[0]


class FrontCamera:
    name = "front"

    def __init__(self, device="auto", width=960, height=600, fps=60.0):
        requested = device
        device = resolve_front_device(device)
        self.cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise RuntimeError(f"cannot open {device}")
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"YUYV"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_FPS, fps)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.raw = bool(self.cap.set(cv2.CAP_PROP_CONVERT_RGB, 0))
        self.width, self.height = width, height
        w = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        h = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        f = self.cap.get(cv2.CAP_PROP_FPS)
        fourcc = int(self.cap.get(cv2.CAP_PROP_FOURCC)).to_bytes(4, "little").decode(errors="replace")
        self.info = {"camera": "front", "driver": f"OpenCV {cv2.__version__} V4L2", "device": device,
                     "device_requested": requested, "device_node": os.path.realpath(device),
                     "requested": [width, height, fps], "actual": [w, h, f], "fourcc": fourcc, "raw_yuyv": self.raw}
        if (w, h) != (width, height):
            raise RuntimeError(f"front camera gave {w}x{h}, requested {width}x{height}")
        self.seq = 0

    def _gray(self, fr):
        if fr.ndim == 3 and fr.shape[2] == 2:                  # raw YUYV as HxWx2: Y in channel 0
            return np.ascontiguousarray(fr[:, :, 0])
        if fr.ndim == 2 and fr.size == self.width * self.height * 2:
            return np.ascontiguousarray(fr.reshape(self.height, self.width, 2)[:, :, 0])
        if fr.ndim == 2 and fr.shape == (self.height, self.width):
            return fr
        return cv2.cvtColor(fr, cv2.COLOR_BGR2GRAY)

    def read(self):
        ok, fr = self.cap.read()
        t = time.monotonic_ns()
        if not ok:
            raise RuntimeError("front camera read failed")
        self.seq += 1
        ms = self.cap.get(cv2.CAP_PROP_POS_MSEC)
        gray = check_frame(self._gray(fr), self.width, self.height, "front")
        return Frame(gray, int(ms * 1e6) if ms and ms > 0 else None, t, self.seq)

    def close(self):
        self.cap.release()


class DirSource:
    """Replays images (sorted by name) as frames; loops if loop=True."""

    def __init__(self, path, name="dir", loop=False, fps=None):
        self.files = sorted(sum((glob.glob(os.path.join(path, e)) for e in ("*.png", "*.jpg", "*.pgm")), []))
        if not self.files:
            raise RuntimeError(f"no images in {path}")
        self.name, self.loop, self.dt = name, loop, (1.0 / fps if fps else 0.0)
        g = cv2.imread(self.files[0], cv2.IMREAD_GRAYSCALE)
        self.height, self.width = g.shape
        self.info = {"camera": name, "driver": "DirSource", "path": path, "n_files": len(self.files)}
        self.i = self.seq = 0

    def read(self):
        if self.i >= len(self.files):
            if not self.loop:
                raise StopIteration
            self.i = 0
        if self.dt:
            time.sleep(self.dt)
        g = cv2.imread(self.files[self.i], cv2.IMREAD_GRAYSCALE)
        self.i += 1
        self.seq += 1
        t = time.monotonic_ns()
        return Frame(g, t, t, self.seq, {"file": os.path.basename(self.files[self.i - 1])})

    def close(self):
        pass


class LatestFrameGrabber:
    """Reads a source continuously in a thread and keeps only the newest frame, so a slower consumer
    (the detector) measures its real processing rate instead of draining a queue. Counts captured frames."""

    def __init__(self, src):
        self.src = src
        self.lock = threading.Condition()
        self.frame = None
        self.n_captured = 0
        self.error = None
        self.stop_ev = threading.Event()
        self.th = threading.Thread(target=self._run, daemon=True)
        self.th.start()

    def _run(self):
        try:
            while not self.stop_ev.is_set():
                f = self.src.read()
                with self.lock:
                    self.frame = f
                    self.n_captured += 1
                    self.lock.notify_all()
        except StopIteration:
            self.error = "end_of_source"
        except Exception as e:                                  # noqa: BLE001  (reported to the caller)
            self.error = repr(e)
        with self.lock:
            self.lock.notify_all()

    def latest(self, after_seq=0, timeout=2.0):
        """Newest frame with seq > after_seq (waits up to timeout); None at end/error."""
        with self.lock:
            ok = self.lock.wait_for(lambda: (self.frame is not None and self.frame.seq > after_seq) or self.error,
                                    timeout)
            if self.frame is not None and self.frame.seq > after_seq:
                return self.frame
            return None if (self.error or not ok) else None

    def stop(self):
        self.stop_ev.set()
        self.th.join(timeout=2.0)
        self.src.close()


def open_camera(name, **kw):
    if name == "down":
        return DownCamera(**kw)
    if name == "front":
        return FrontCamera(**kw)
    raise ValueError(name)
