"""Camera start-up checks (Pi bug 2026-11-29: libcamera gave the down camera 640x480 XBGR8888, the detector got a
3-D array, the camera process died and bench_detect hung). Fake picamera2 module; no camera hardware needed."""
import subprocess
import sys
import time
import types
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "field"))
from himat_field import cameras as C  # noqa: E402


def test_check_frame():
    C.check_frame(np.zeros((1088, 1456), np.uint8), 1456, 1088)
    for bad in (np.zeros((480, 640, 4), np.uint8), np.zeros((1088, 1456), np.uint16), np.zeros((1088, 1440), np.uint8)):
        with pytest.raises(RuntimeError):
            C.check_frame(bad, 1456, 1088, "down")


class FakeRequest:
    def __init__(self, arr, crop=(0, 0, 1456, 1088)):
        self.arr, self.crop = arr, crop

    def make_array(self, name):
        assert name == "main"
        return self.arr

    def get_metadata(self):
        return {"SensorTimestamp": time.monotonic_ns(), "ExposureTime": 2000, "ScalerCrop": self.crop}

    def release(self):
        pass


PREVIEW = {"main": {"size": (640, 480), "format": "XBGR8888"}, "raw": {"size": (1456, 1088), "format": "SBGGR10_CSI2P"}}


def fake_picamera2(force_applied=None, crop=(0, 0, 1456, 1088)):
    """Stateful fake: frames follow the LAST configure(); records every configure/start call. Reading sensor_modes
    re-configures to the default preview config, as the real picamera2 property does (the 2026-11-29 Pi bug)."""
    calls = []

    class Picamera2:
        camera_properties = {"PixelArraySize": (1456, 1088), "Model": "imx296"}
        camera_controls = {"FrameRate": None, "ScalerCrop": None}

        def __init__(self, num=0):
            self.cfg = None

        def create_video_configuration(self, main=None, controls=None, buffer_count=4, **kw):
            calls.append(("create_video_configuration", main, kw))
            return {"main": dict(main), "raw": {"size": (1456, 1088), "format": "SBGGR10_CSI2P"}, "controls": controls}

        def create_preview_configuration(self, **kw):
            return dict(PREVIEW)

        def configure(self, cfg=None):
            calls.append(("configure", cfg))
            self.cfg = force_applied if force_applied is not None else (cfg if isinstance(cfg, dict) else dict(PREVIEW))

        @property
        def sensor_modes(self):                         # real picamera2: probes the modes by configuring
            calls.append(("sensor_modes",))
            self.configure(self.create_preview_configuration(raw={"size": (1456, 1088)}))
            return [{"size": (1456, 1088), "format": "SRGGB10_CSI2P"}]

        def camera_configuration(self):
            return self.cfg

        def start(self, *args, **kw):
            calls.append(("start", args, kw))

        def capture_request(self):
            m = self.cfg["main"]
            if m["format"] == "YUV420":
                w, h = m["size"]
                a = np.zeros((h * 3 // 2, w), np.uint8)
                a[:h, :w] = 77
            else:
                w, h = m["size"]
                a = np.zeros((h, w, 4), np.uint8)
            return FakeRequest(a, crop)

        def stop(self):
            pass

        def close(self):
            pass
    return types.SimpleNamespace(Picamera2=Picamera2), calls


def assert_one_configure_and_plain_start(calls):
    conf = [c for c in calls if c[0] == "configure"]
    starts = [c for c in calls if c[0] == "start"]
    assert ("sensor_modes",) not in calls, "sensor_modes must not be read (it re-configures the camera)"
    assert len(conf) == 1, f"exactly one configure(), got {len(conf)}"
    assert conf[0][1]["main"] == {"size": (1456, 1088), "format": "YUV420"}
    assert len(starts) == 1 and starts[0][1] == () and starts[0][2] == {}, f"start() without arguments, got {starts}"


def test_down_camera_one_configure_plain_start_yuv420(monkeypatch):
    mod, calls = fake_picamera2()
    monkeypatch.setitem(sys.modules, "picamera2", mod)
    cam = C.DownCamera()
    frames = C.startup_check(cam)
    assert frames[0]["shape"] == [1088, 1456] and frames[0]["dtype"] == "uint8"
    f = cam.read()
    assert f.gray.shape == (1088, 1456) and f.gray.dtype == np.uint8 and int(f.gray.max()) == 77   # Y plane only
    assert_one_configure_and_plain_start(calls)          # also after reads


def test_fake_reproduces_the_pi_bug_if_sensor_modes_is_read(monkeypatch):
    """Guard on the test itself: reading sensor_modes after configure() leaves the 640x480 XBGR8888 preview config,
    which DownCamera must refuse (as the Pi showed)."""
    mod, calls = fake_picamera2()
    cam = mod.Picamera2()
    cam.configure(cam.create_video_configuration(main={"size": (1456, 1088), "format": "YUV420"}))
    _ = cam.sensor_modes
    assert cam.camera_configuration()["main"] == {"size": (640, 480), "format": "XBGR8888"}
    assert len([c for c in calls if c[0] == "configure"]) == 2


def test_down_camera_refuses_the_pi_fallback_config(monkeypatch):
    """If libcamera still applies 640x480 XBGR8888 -> refuse at start (not in the detector)."""
    mod, calls = fake_picamera2(force_applied=dict(PREVIEW))
    monkeypatch.setitem(sys.modules, "picamera2", mod)
    with pytest.raises(RuntimeError, match="640.*XBGR8888"):
        C.DownCamera()


def test_down_camera_refuses_a_cropped_sensor(monkeypatch):
    mod, calls = fake_picamera2(crop=(228, 0, 1000, 1088))
    monkeypatch.setitem(sys.modules, "picamera2", mod)
    cam = C.DownCamera()
    with pytest.raises(RuntimeError, match="ScalerCrop"):
        C.startup_check(cam)


def test_bench_detect_exits_when_a_camera_fails():
    """On the OMEN there is no picamera2 and no B0495: both camera processes fail at start. bench_detect must report
    and exit non-zero within seconds, not wait duration + 60 s."""
    t0 = time.monotonic()
    r = subprocess.run([sys.executable, str(REPO / "field/tools/bench_detect.py"), "--camera", "both", "--duration",
                        "120", "--out-root", "/tmp/himat_bench_test"], capture_output=True, text=True, timeout=90)
    dt = time.monotonic() - t0
    assert r.returncode == 1, r.stdout + r.stderr
    assert "ERROR" in r.stdout and dt < 45, (dt, r.stdout)


def test_tag_check_top_edge_angle():
    """field/tools/tag_check.py rotation convention (corners lb, rb, rt, lt): 0 = image up, +90 = image right.
    Also verified end-to-end with the AprilRobotics detector on rendered tags rotated by 0, 90, -90, 180, 30 deg, and
    against SITL detections (front tags ~+2 deg, down tags ~+97 deg with the layout.yaml tag yaw)."""
    sys.path.insert(0, str(REPO / "field" / "tools"))
    from tag_check import top_angle_deg
    up = [[0, 10], [10, 10], [10, 0], [0, 0]]           # lb, rb, rt, lt in image px (y down): top is image-up
    assert top_angle_deg(up) == pytest.approx(0.0)
    right = [[0, 0], [0, 10], [10, 10], [10, 0]]        # rotated 90 deg clockwise: top points image-right
    assert top_angle_deg(right) == pytest.approx(90.0)
    assert abs(top_angle_deg([[10, 0], [0, 0], [0, 10], [10, 10]])) == pytest.approx(180.0)
