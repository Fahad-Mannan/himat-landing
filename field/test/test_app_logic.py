"""Field app phase logic with a fake MAVLink link: OBSERVE mode never commands the vehicle; command mode
follows the ROS node's sequence (GUIDED -> arm -> takeoff -> velocity setpoints)."""
import subprocess
import sys
import types
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "field"))


class FakeMav:
    def __init__(self, url):
        self.calls = []
        self.armed = False
        self.mode = "STABILIZE"
        self.pose_cbs = []

    def set_mode(self, m):
        self.calls.append(("set_mode", m))
        self.mode = m

    def arm(self):
        self.calls.append(("arm",))
        self.armed = True
        return True

    def takeoff(self, h):
        self.calls.append(("takeoff", h))

    def send_vel_yaw(self, v, y):
        self.calls.append(("vel",))


@pytest.fixture(scope="module")
def world(tmp_path_factory):
    out = tmp_path_factory.mktemp("w")
    subprocess.run([sys.executable, str(REPO / "scripts/gen_world.py"), "--profile", "campaign", "--name", "t",
                    "--out", str(out), "--quiet"], check=True)
    return out / "t"


def make_app(world, tmp_path, allow, monkeypatch, pilot_takeoff=False):
    from himat_field import app as A
    monkeypatch.setattr(A, "MavLink", FakeMav)
    a = types.SimpleNamespace(world_dir=str(world), calib_down=None, calib_front=None,
                              config=str(REPO / "src/himat_control/config/hard_switch.yaml"),
                              mav="fake", out=str(tmp_path), allow_commands=allow, source="pi", pilot_takeoff=pilot_takeoff,
                              gz_clock_topic="/clock")
    return A.App(a)


def fly(app, n=200, h=4.0, t0=None, z_off=0.0, guidance=True):
    """Tick the app at 20 Hz. Time continues from the previous call on the same app (monotonic clock).
    h = height above the take-off ground while ARMED (disarmed = on the ground, h 0); z_off = EKF origin offset of
    LOCAL_POSITION_NED z on the ground (field 2026-11-30: +7.1 / +10.2 m). guidance: front sighting of ID 0 each tick."""
    t0 = getattr(app, "_test_t", 100.0) if t0 is None else t0
    for i in range(n):
        t = t0 + 0.05 * i
        app._test_t = t + 0.05
        app._pose(t, [0.0, 0.0, (h if app.mav.armed else 0.0) + z_off], [0, 0, 0.7071, 0.7071])
        if guidance:
            app.note_obs([{"t": t, "camera": "front", "tag_id": 0}])
        app.tick(t)


def test_observe_mode_sends_nothing(world, tmp_path, monkeypatch):
    app = make_app(world, tmp_path, False, monkeypatch)
    fly(app, n=20)                                         # on the ground
    app.mav.armed = True                                   # pilot flies
    fly(app)
    assert app.phase == "OBSERVE" and app.mav.calls == []
    assert app.core.state is not None                      # core runs and is logged, never sent


def test_command_mode_sequence(world, tmp_path, monkeypatch):
    app = make_app(world, tmp_path, True, monkeypatch)
    fly(app)
    kinds = [c[0] for c in app.mav.calls]
    assert kinds[:3] == ["set_mode", "arm", "takeoff"] and app.mav.calls[0][1] == "GUIDED"
    assert app.phase == "CORE" and "vel" in kinds


def test_pilot_override_latches_and_silences(world, tmp_path, monkeypatch):
    app = make_app(world, tmp_path, True, monkeypatch)
    fly(app)
    assert app.phase == "CORE"
    app.mav.mode = "LOITER"                                # pilot flips the mode switch
    n = len(app.mav.calls)
    fly(app, n=100)
    assert app.phase == "OVERRIDE" and len(app.mav.calls) == n
    app.mav.mode = "GUIDED"                                # back to GUIDED: still latched, still silent
    fly(app, n=50)
    assert app.phase == "OVERRIDE" and len(app.mav.calls) == n


def test_override_after_app_requested_land(world, tmp_path, monkeypatch):
    app = make_app(world, tmp_path, True, monkeypatch)
    fly(app)
    app.request_mode("LAND")                               # app hands over to LAND (as at h_land)
    app.core.state = "LAND"
    fly(app, n=20)
    assert app.phase == "CORE"                             # LAND was requested by the app: no override
    app.mav.mode = "LOITER"                                # pilot takes over during LAND
    n = len(app.mav.calls)
    fly(app, n=60)
    assert app.phase == "OVERRIDE" and len(app.mav.calls) == n   # LAND is never re-requested


def test_pilot_takeoff_never_arms(world, tmp_path, monkeypatch):
    app = make_app(world, tmp_path, True, monkeypatch, pilot_takeoff=True)
    fly(app, n=50)
    assert app.phase == "WAIT_GUIDED" and app.mav.calls == []
    app.mav.armed, app.mav.mode = True, "LOITER"
    fly(app, n=50)
    assert app.phase == "WAIT_GUIDED" and app.mav.calls == []
    app.mav.mode = "GUIDED"                                # pilot hands over at h_app
    fly(app, n=50)
    kinds = {c[0] for c in app.mav.calls}
    assert app.phase == "CORE" and kinds == {"vel"}


def test_cli_refuses_commands_on_pi_without_pilot_takeoff(tmp_path):
    r = subprocess.run([sys.executable, str(REPO / "field/himat_field/app.py"), "--mav", "x", "--world-dir", "x",
                        "--config", "x", "--out", str(tmp_path), "--allow-commands"], capture_output=True, text=True)
    assert r.returncode == 2 and "--pilot-takeoff" in r.stderr


def test_pi_loads_real_lens_from_cameras_yaml(world, tmp_path, monkeypatch):
    app = make_app(world, tmp_path, False, monkeypatch)
    assert set(app.calib) == {"down", "front"}
    assert app.calib["down"]["source"] == "cameras.yaml real_lens"
    assert app.calib["front"]["D"][0] == pytest.approx(-0.0443, abs=1e-3)       # real lens, not the rendered D = 0
    assert app.loc.cams["down"]["K"][0] == pytest.approx(1898.39, abs=0.1)


def test_resolve_front_device(monkeypatch):
    from himat_field import cameras as C
    monkeypatch.setattr(C.glob, "glob", lambda p: ["/dev/v4l/by-id/usb-Arducam_B0495_USB3_2.3MP-video-index0",
                                                    "/dev/v4l/by-id/usb-Logi_Webcam-video-index0"])
    assert C.resolve_front_device("auto").endswith("Arducam_B0495_USB3_2.3MP-video-index0")
    assert C.resolve_front_device("/dev/video1") == "/dev/video1"
    monkeypatch.setattr(C.glob, "glob", lambda p: [])
    with pytest.raises(RuntimeError):
        C.resolve_front_device("auto")


@pytest.mark.parametrize("bearing", [0.0, 73.5, 200.0, 359.0])
def test_set_heading_matches_generator(tmp_path, bearing):
    """field/tools/set_heading.py (Pi, PyYAML only) gives the same layout.yaml as the generator at that bearing."""
    import yaml
    for name, hd in (("a", 0.0), ("b", bearing)):
        subprocess.run([sys.executable, str(REPO / "scripts/gen_world.py"), "--profile", "campaign", "--name", name,
                        "--out", str(tmp_path), "--quiet", "--set", f"approach.heading_deg={hd}"], check=True)
    lay = tmp_path / "a" / "layout.yaml"
    subprocess.run([sys.executable, str(REPO / "field/tools/set_heading.py"), "--layout", str(lay), "--bearing",
                    str(bearing)], check=True, capture_output=True)
    got, ref = yaml.safe_load(open(lay)), yaml.safe_load(open(tmp_path / "b" / "layout.yaml"))
    for k, v in ref.items():
        if k == "b_enu_m":
            assert got[k] == pytest.approx(v, abs=1e-5)
        elif k != "approach_heading_deg":
            assert got[k] == v, k
    assert got["approach_heading_deg"] == pytest.approx(bearing)


# ---- Field switch mapping (Fahad 2026-11-29): SwC CH9 up/middle/down = LOITER/GUIDED/LAND (FLTMODE_CH 9),
#      SwB CH8 down = LOITER (RC8_OPTION 56), SwD CH10 down = RTL (RC10_OPTION 4); released aux switch -> SwC mode.
def handed_over(world, tmp_path, monkeypatch):
    app = make_app(world, tmp_path, True, monkeypatch, pilot_takeoff=True)
    fly(app, n=10)                                       # app started on the ground, disarmed
    app.mav.armed, app.mav.mode = True, "LOITER"        # pilot took off in Loiter (SwC up), hovers at 4 m
    fly(app, n=20)
    assert app.phase == "WAIT_GUIDED" and app.mav.calls == []
    app.mav.mode = "GUIDED"                              # SwC middle: hand-over
    fly(app, n=40)
    assert app.phase == "CORE" and {c[0] for c in app.mav.calls} == {"vel"}
    return app


def test_handover_on_swc_guided_needs_height(world, tmp_path, monkeypatch):
    app = make_app(world, tmp_path, True, monkeypatch, pilot_takeoff=True)
    fly(app, n=10)
    app.mav.armed, app.mav.mode = True, "GUIDED"         # SwC middle too early, at 2 m: the app waits
    fly(app, n=40, h=2.0)
    assert app.phase == "WAIT_GUIDED" and app.mav.calls == []
    fly(app, n=20, h=4.0)                                # at h_app (>= 0.95 x 4.0 m): starts
    assert app.phase == "CORE"


@pytest.mark.parametrize("mode", ["LOITER", "LAND", "RTL"])     # SwC up, SwC down, SwD down (or a failsafe)
def test_any_pilot_mode_change_latches_override(world, tmp_path, monkeypatch, mode):
    app = handed_over(world, tmp_path, monkeypatch)
    app.mav.mode = mode
    n = len(app.mav.calls)
    fly(app, n=40)
    assert app.phase == "OVERRIDE" and len(app.mav.calls) == n


def test_swb_loiter_then_release_back_to_guided_stays_latched(world, tmp_path, monkeypatch):
    app = handed_over(world, tmp_path, monkeypatch)
    app.mav.mode = "LOITER"                              # SwB down
    fly(app, n=10)
    app.mav.mode = "GUIDED"                              # SwB up: ArduPilot returns to the SwC mode (Guided)
    n = len(app.mav.calls)
    fly(app, n=80)
    assert app.phase == "OVERRIDE" and len(app.mav.calls) == n    # no new setpoints: vehicle holds (GUID_TIMEOUT 3 s)


class StreamMav(FakeMav):
    def __init__(self, url):
        super().__init__(url)
        self.pos_ned = self.att = None

    def request_streams(self, hz_pos, hz_att):
        self.calls.append(("request_streams", hz_pos, hz_att))


@pytest.mark.parametrize("have, policy, expect", [(True, "fallback", "streams_ok"), (False, "fallback", "stream_request"),
                                                  (False, "never", "no_streams")])
def test_stream_rate_fallback(world, tmp_path, monkeypatch, have, policy, expect):
    from himat_field import app as A
    monkeypatch.setattr(A, "MavLink", StreamMav)
    a = types.SimpleNamespace(world_dir=str(world), calib_down=None, calib_front=None,
                              config=str(REPO / "src/himat_control/config/hard_switch.yaml"), mav="fake",
                              out=str(tmp_path), allow_commands=False, source="pi", pilot_takeoff=False,
                              gz_clock_topic="/clock", sitl=False, stream_request=policy, stream_hz=None)
    app = A.App(a)
    if have:                                             # SR2_POSITION / SR2_EXTRA1 25 deliver
        app.mav.pos_ned, app.mav.att = np.zeros(3), (0.0, 0.0, 0.0)
    ev = app.ensure_streams(wait_s=0.1)
    assert ev["event"] == expect
    sent = [c for c in app.mav.calls if c[0] == "request_streams"]
    assert sent == ([("request_streams", 25.0, 25.0)] if expect == "stream_request" else [])


# ---- GCS text cue (--gcs-text)
def test_gcs_text_logic():
    from himat_field.app import GcsText
    g = GcsText(h_app=4.0)
    seq = []
    for i in range(400):                                   # 20 s at 20 Hz: climb 0 -> 4 m in Loiter, then Guided
        t = 0.05 * i
        h = min(4.0, 0.3 * t)
        mode = "LOITER" if t < 16 else "GUIDED"
        phase = "WAIT_GUIDED" if t < 16.5 else "CORE"
        out = g.update(t, phase, True, mode, h)
        if out:
            seq.append((round(t, 2), out[0], out[1]))
    texts = [s[1] for s in seq]
    assert texts[0].startswith("HiMAT waiting: alt low 0.0/3.8 m")
    low = [s for s in seq if "alt low" in s[1]]
    assert len(low) == 3 and all(b[0] - a[0] >= 5.0 for a, b in zip(low, low[1:]))   # repeats every 5 s, not spam
    assert texts.count("HiMAT ready: SwC to Guided") == 1 and texts.count("HiMAT active") == 1
    assert texts.index("HiMAT ready: SwC to Guided") < texts.index("HiMAT active")
    assert all(len(x) <= 50 for x in texts)
    assert g.update(30.0, "OVERRIDE", True, "LOITER", 4.0) == ("HiMAT OVERRIDE (LOITER)", 4)
    assert g.update(31.5, "OVERRIDE", True, "LOITER", 4.0) is None       # once
    assert GcsText(4.0).update(0.0, "WAIT_GUIDED", False, "LOITER", 0.2) is None   # disarmed on the ground: silent


class TextMav(FakeMav):
    def send_statustext(self, text, severity=6):
        self.calls.append(("statustext", text, severity))


def test_gcs_text_in_app_only_with_flag(world, tmp_path, monkeypatch):
    from himat_field import app as A
    for flag in (False, True):
        monkeypatch.setattr(A, "MavLink", TextMav)
        a = types.SimpleNamespace(world_dir=str(world), calib_down=None, calib_front=None,
                                  config=str(REPO / "src/himat_control/config/hard_switch.yaml"), mav="fake",
                                  out=str(tmp_path / str(flag)), allow_commands=True, source="pi", pilot_takeoff=True,
                                  gz_clock_topic="/clock", gcs_text=flag)
        app = A.App(a)
        fly(app, n=10)                                   # started on the ground, disarmed (ground reference)
        app.mav.armed, app.mav.mode = True, "LOITER"
        fly(app, n=40, h=2.0)
        fly(app, n=40, h=4.0)
        app.mav.mode = "GUIDED"
        fly(app, n=40)
        app.mav.mode = "LOITER"
        fly(app, n=40)
        texts = [c[1] for c in app.mav.calls if c[0] == "statustext"]
        if not flag:
            assert texts == []
        else:
            assert texts[0].startswith("HiMAT waiting: alt low") and "HiMAT ready: SwC to Guided" in texts
            assert texts[-2:] == ["HiMAT active", "HiMAT OVERRIDE (LOITER)"]
            assert app.phase == "OVERRIDE"
            # nothing but text and velocity setpoints was ever sent (pilot take-off mode)
            assert {c[0] for c in app.mav.calls} == {"statustext", "vel"}


# ---- tracked descent (--tracked-descent, pre-registered 2026-11-29 20:31)
def test_tracked_descent_flag_sets_core_param(world, tmp_path, monkeypatch):
    from himat_field import app as A
    monkeypatch.setattr(A, "MavLink", FakeMav)
    base = dict(world_dir=str(world), calib_down=None, calib_front=None,
                config=str(REPO / "src/himat_control/config/hard_switch.yaml"), mav="fake", allow_commands=True,
                source="pi", pilot_takeoff=True, gz_clock_topic="/clock")
    off = A.App(types.SimpleNamespace(out=str(tmp_path / "off"), **base))
    on = A.App(types.SimpleNamespace(out=str(tmp_path / "on"), tracked_descent=True, **base))
    assert off.P.tracked_descent is False and on.P.tracked_descent is True
    assert on.P.td_v_desc == 0.5 and on.P.td_v_xy_max == 0.15 and on.P.td_h_handover == 0.30 and on.P.td_t_blind_max == 2.0


@pytest.mark.parametrize("mode", ["LOITER", "LAND", "RTL"])
def test_override_unchanged_in_tracked_descent(world, tmp_path, monkeypatch, mode):
    app = handed_over(world, tmp_path, monkeypatch)
    app.P.tracked_descent = True
    app.core.state = "TRACKED_DESCENT"               # pilot / failsafe changes the mode during the tracked descent
    app.mav.mode = mode
    n = len(app.mav.calls)
    fly(app, n=30)
    assert app.phase == "OVERRIDE" and len(app.mav.calls) == n


def test_app_requested_land_after_tracked_descent_is_not_override(world, tmp_path, monkeypatch):
    app = handed_over(world, tmp_path, monkeypatch)
    app.request_mode("LAND")                         # the core handed over at 0.30 m
    app.core.state = "LAND"
    app.mav.mode = "LAND"
    fly(app, n=20)
    assert app.phase == "CORE"


@pytest.mark.parametrize("zero_first", [True, False])
def test_app_sends_zero_setpoint_before_land_on_tracked_exit(world, tmp_path, monkeypatch, zero_first):
    from himat_control.core import Command
    app = handed_over(world, tmp_path, monkeypatch)
    monkeypatch.setattr(app.core, "update", lambda t, pos, obs=(): Command(
        vel=np.zeros(3), yaw=0.0, target=np.zeros(3), mode_request="LAND", zero_first=zero_first))
    n = len(app.mav.calls)
    fly(app, n=1)
    new = app.mav.calls[n:]
    assert new == ([("vel",), ("set_mode", "LAND")] if zero_first else [("set_mode", "LAND")])
    assert app.phase == "CORE"                         # LAND was requested by the app: no override


def test_field_folder_for_the_pi(tmp_path, monkeypatch):
    """field/pad/field_design (what the Pi runs): measured front mount (+0.18, 0, -0.095) and tilt 49.0, real lens
    calibrations, rest height 0.22; the app loads it with the real K/D and the new extrinsics."""
    import yaml
    from himat_field import app as A
    fd = REPO / "field/pad/field_design"
    cams = yaml.safe_load(open(fd / "cameras.yaml"))
    lay = yaml.safe_load(open(fd / "layout.yaml"))
    assert cams["front"]["T_body_optical"]["xyz_m"] == pytest.approx([0.18, 0.0, -0.095])
    assert cams["down"]["T_body_optical"]["xyz_m"] == pytest.approx([-0.02, 0.02, -0.17])
    assert cams["front"]["tilt_deg"] == pytest.approx(49.0) and lay["front_tilt_deg"] == pytest.approx(49.0)
    assert lay["vehicle_rest_height_m"] == pytest.approx(0.22)
    monkeypatch.setattr(A, "MavLink", FakeMav)
    a = types.SimpleNamespace(world_dir=str(fd), calib_down=None, calib_front=None,
                              config=str(REPO / "src/himat_control/config/hard_switch.yaml"), mav="fake",
                              out=str(tmp_path), allow_commands=False, source="pi", pilot_takeoff=False,
                              gz_clock_topic="/clock")
    app = A.App(a)
    assert app.calib["front"]["source"] == "cameras.yaml real_lens"
    assert app.loc.cams["front"]["t"] == pytest.approx([0.18, 0.0, -0.095])
    assert app.loc.cams["front"]["K"][0] == pytest.approx(657.9, abs=0.1)        # real lens, not the sim pinhole
    # sim config stays on the nominal mount
    cfg = yaml.safe_load(open(REPO / "sim/config/default.yaml"))
    assert cfg["cameras"]["front"]["mount_xyz_m"] == pytest.approx([0.20, 0.0, -0.075])


def test_camera_failure_before_core_ends_the_run(world, tmp_path, monkeypatch):
    app = make_app(world, tmp_path, True, monkeypatch, pilot_takeoff=True)
    app.mav.armed, app.mav.mode = True, "LOITER"
    fly(app, n=5)
    assert app.phase == "WAIT_GUIDED"
    app.camera_failed("down", "start: RuntimeError('down: libcamera applied main (640, 480) XBGR8888')")
    assert app.phase == "DONE" and app.mav.calls == []                 # never hands over on one camera


def test_camera_failure_in_core_is_logged_and_core_continues(world, tmp_path, monkeypatch):
    app = handed_over(world, tmp_path, monkeypatch)
    app.camera_failed("front", "detect: error")
    assert app.phase == "CORE" and app.cam_failed == {"front": "detect: error"}


# ---- detector settings as launched on the Pi (decimate 2 / 2 threads / refine / 15 Hz; layout.yaml block not used)
PI_OBSERVE_CMD = ["--mav", "/dev/ttyAMA0,115200", "--source", "pi", "--world-dir", "field/pad/field_design",
                  "--config", "src/himat_control/config/hard_switch.yaml", "--out", "/tmp/x"]


def test_pi_launch_uses_field_detector_settings(tmp_path, monkeypatch):
    from himat_field import app as A
    for k in ("HIMAT_DECIMATE", "HIMAT_STREAM_HZ", "HIMAT_TRACKED_DESCENT", "HIMAT_GCS_TEXT"):
        monkeypatch.delenv(k, raising=False)
    a = A.build_parser().parse_args(PI_OBSERVE_CMD)
    a.world_dir, a.config, a.out = str(REPO / a.world_dir), str(REPO / a.config), str(tmp_path)
    monkeypatch.setattr(A, "MavLink", FakeMav)
    app = A.App(a)
    w = app.worker_args()
    assert w == {"threads": 2, "decimate": 2.0, "refine_edges": True, "rate_hz": 15.0}
    printed = app.announce_detector()
    assert printed == w


def test_camera_worker_builds_the_detector_it_is_given(tmp_path, monkeypatch):
    """camera_worker (the process that runs on the Pi) constructs TagDetector with the worker args."""
    import queue as Q
    import threading
    import cv2
    from himat_field import app as A
    from himat_field import apriltag_detect as AD
    from himat_field import cameras as C
    built = {}

    class RecDetector:
        def __init__(self, **kw):
            built.update(kw)

        def info(self):
            return {"backend": "fake", "settings": built}

        def detect(self, g):
            return [], 0.0
    monkeypatch.setattr(AD, "TagDetector", RecDetector)
    img = tmp_path / "img"
    img.mkdir()
    cv2.imwrite(str(img / "f0.png"), np.zeros((600, 960), np.uint8))
    monkeypatch.setattr(C, "open_camera", lambda name, **kw: C.DirSource(str(img), name=name, loop=True))
    q, stop = Q.Queue(), threading.Event()
    args = dict(A.App.worker_args(types.SimpleNamespace(a=A.build_parser().parse_args(PI_OBSERVE_CMD))),
                fps={"down": 30, "front": 30}, front_device="auto", exposure_us=None)
    threading.Timer(0.5, stop.set).start()
    A.camera_worker("front", "pi", args, q, stop)
    first = q.get(timeout=2)
    assert built == {"threads": 2, "decimate": 2.0, "refine_edges": True}
    assert first[3]["rate_cap_hz"] == 15.0 and first[3]["startup_frames"][0]["shape"] == [600, 960]


def test_field_folder_detector_block_matches_field_settings():
    import yaml
    lay = yaml.safe_load(open(REPO / "field/pad/field_design/layout.yaml"))
    for cam in ("down", "front"):
        assert lay["detector"][cam] == {"decimate": 2.0, "threads": 2}
    cfg = yaml.safe_load(open(REPO / "sim/config/default.yaml"))
    assert cfg["detector"]["down"]["decimate"] == 1.0                     # sim keeps decimate 1


def test_field_folder_landing_tag_is_measured_size_sim_is_not():
    import yaml
    lay = yaml.safe_load(open(REPO / "field/pad/field_design/layout.yaml"))
    assert lay["landing"]["black_edge_m"] == pytest.approx(0.178) and lay["guidance"]["black_edge_m"] == pytest.approx(0.75)
    cfg = yaml.safe_load(open(REPO / "sim/config/default.yaml"))
    assert cfg["tags"]["landing"]["black_edge_m"] == pytest.approx(0.169)


# ---- latency test aid (pre-registered 2026-11-29 23:41)
def test_delay_line_holds_results_without_blocking():
    import time as T
    from himat_field.app import DelayLine
    got = []
    dl = DelayLine(lambda item: got.append((T.monotonic(), item)), 0.12)
    t0 = T.monotonic()
    for i in range(10):                                   # 15 Hz worth of results, submitted back-to-back
        s0 = T.monotonic()
        dl.submit(t0 + i / 15.0, i)
        assert T.monotonic() - s0 < 0.01                  # never blocks the detector
    T.sleep(0.12 + 10 / 15.0 + 0.1)
    dl.close()
    assert [g[1] for g in got] == list(range(10))         # order kept
    for (t_out, i) in got:
        assert t_out >= t0 + i / 15.0 + 0.12 - 1e-3      # not before image time + target
        assert t_out <= t0 + i / 15.0 + 0.12 + 0.03      # and not much later


def test_delay_line_zero_is_pass_through():
    from himat_field.app import DelayLine
    got = []
    DelayLine(got.append, 0.0).submit(0.0, "x")
    assert got == ["x"]


def test_latency_aid_refused_on_the_pi(tmp_path):
    r = subprocess.run([sys.executable, str(REPO / "field/himat_field/app.py"), "--source", "pi", "--world-dir", "x",
                        "--config", "x", "--out", str(tmp_path), "--sim-latency-ms-down", "120"],
                       capture_output=True, text=True)
    assert r.returncode == 2 and "SITL test aid" in r.stderr


# ---- EKF origin offset (field finding 2026-11-30): LOCAL_POSITION_NED z = +7.1 / +10.2 m on the ground at arming.
def armed_on_ground(world, tmp_path, monkeypatch, off, mode="LOITER"):
    app = make_app(world, tmp_path, True, monkeypatch, pilot_takeoff=True)
    fly(app, n=20, z_off=off)                            # disarmed on the ground: z_ground sampled
    app.mav.armed, app.mav.mode = True, mode
    return app


@pytest.mark.parametrize("off", [7.1, 10.2])
def test_offset_guided_on_the_ground_does_not_start(world, tmp_path, monkeypatch, off):
    """Old code: z >= 0.95 h_app was already true on the ground, so SwC to Guided right after arming started CORE."""
    app = armed_on_ground(world, tmp_path, monkeypatch, off, mode="GUIDED")
    fly(app, n=40, h=0.0, z_off=off)
    assert app.z_ground == pytest.approx(off) and app.phase == "WAIT_GUIDED" and app.mav.calls == []
    fly(app, n=40, h=2.0, z_off=off)                     # 2 m above ground: still waiting
    assert app.phase == "WAIT_GUIDED" and app.mav.calls == []


@pytest.mark.parametrize("off", [7.1, 10.2])
def test_offset_handover_at_h_app_holds_height(world, tmp_path, monkeypatch, off):
    app = armed_on_ground(world, tmp_path, monkeypatch, off)
    fly(app, n=20, h=4.0, z_off=off)
    app.mav.mode = "GUIDED"
    fly(app, n=2, h=4.0, z_off=off, guidance=True)
    assert app.phase == "CORE"
    rest = float(app.layout["vehicle_rest_height_m"])
    assert app.core.z_tag_default == pytest.approx(off - rest)
    z_app = app.core.z_tag_default + app.P.h_app       # SEARCH target height (before any tag track) ~ off + 3.78
    assert abs((off + 4.0) - z_app) < 0.3


def test_handover_needs_the_guidance_tag_in_view(world, tmp_path, monkeypatch):
    app = armed_on_ground(world, tmp_path, monkeypatch, 7.1)
    fly(app, n=20, h=4.0, z_off=7.1, guidance=False)
    app.mav.mode = "GUIDED"
    fly(app, n=40, h=4.0, z_off=7.1, guidance=False)
    assert app.phase == "WAIT_GUIDED" and app.mav.calls == []
    fly(app, n=2, h=4.0, z_off=7.1, guidance=True)
    assert app.phase == "CORE"


def test_app_started_after_arming_never_hands_over(world, tmp_path, monkeypatch):
    app = make_app(world, tmp_path, True, monkeypatch, pilot_takeoff=True)
    app.mav.armed, app.mav.mode = True, "GUIDED"           # no disarmed sample: no ground reference
    fly(app, n=60, h=4.0, z_off=7.1)
    assert app.z_ground is None and app.phase == "WAIT_GUIDED" and app.mav.calls == []


@pytest.mark.parametrize("off", [7.1, 10.2])
def test_observe_core_does_not_start_on_the_ground(world, tmp_path, monkeypatch, off):
    """F02 / F03 2026-11-30: the OBSERVE core started on the ground (z 7.3 / 9.9 m) and ran SEARCH into ABORT."""
    app = make_app(world, tmp_path, False, monkeypatch)
    fly(app, n=20, z_off=off)
    app.mav.armed = True
    fly(app, n=40, h=0.5, z_off=off)
    assert app.core.state is None
    fly(app, n=40, h=4.0, z_off=off)
    assert app.core.state is not None


def test_gcs_text_offset_and_guidance():
    from himat_field.app import GcsText
    g = GcsText(4.0)
    assert g.update(0.0, "WAIT_GUIDED", True, "LOITER", None)[0].startswith("HiMAT: no ground ref")
    g = GcsText(4.0)
    assert "alt low 0.0" in g.update(0.0, "WAIT_GUIDED", True, "LOITER", 0.0)[0]
    assert "guidance tag not in view" in g.update(2.0, "WAIT_GUIDED", True, "LOITER", 4.0, guidance=False)[0]
    assert g.update(4.0, "WAIT_GUIDED", True, "LOITER", 4.0, guidance=True)[0] == "HiMAT ready: SwC to Guided"
