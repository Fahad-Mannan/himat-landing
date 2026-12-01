"""State-machine tests with a kinematic vehicle and synthetic, noise-free tag observations."""
import math

import numpy as np
import pytest

from himat_control.core import HimatCore, Params
from himat_control.handoff import HardSwitch

LAYOUT = {"guidance": {"id": 0}, "landing": {"id": 1}, "b_tagframe_m": [0.0, -2.0, 0.0],
          "b_enu_m": [0.0, -2.0, 0.0], "vehicle_rest_height_m": 0.195, "approach_yaw_enu_rad": math.pi / 2}
Z_TAG = -0.195
P_L = np.array([0.0, 10.0, Z_TAG])      # landing tag, local frame (start at origin, travel north)
P_G = np.array([0.0, 12.0, Z_TAG])
YAW_G = 0.0                              # guidance tag x axis = east (image-top = north)


def visible(pos, tag, max_front):
    """Crude camera model: front sees tags 1.5-max_front m ahead (north); down sees tags in a cone."""
    d = tag - pos
    h = pos[2] - tag[2]
    out = []
    if 1.5 < d[1] < max_front and abs(d[0]) < 0.6 * d[1] and h > 0.5:
        out.append("front")
    if h > 0.29 and abs(d[1]) < h * math.tan(math.radians(22)) and abs(d[0]) < h * math.tan(math.radians(17)):
        out.append("down")
    return out


def fly(core, pos, t_end=200.0, dt=0.05, drop=None, drift=(0.0, 0.0)):
    """Integrate commanded velocity; drop(t) -> set of tag ids hidden at time t.
    drift = EKF local-frame drift rate u (ENU, m/s): local = true + u t, and ArduPilot tracks the
    commanded velocity in the drifting frame, so true velocity = v_cmd - u. Returns TRUE position."""
    t = 0.0
    u = np.array([drift[0], drift[1], 0.0])
    core.start(t, pos, math.pi / 2)
    land_t = None
    while t < t_end:
        d = u * t
        obs = []
        for tid, p, yaw, rmax in ((0, P_G, YAW_G, 13.0), (1, P_L, 0.0, 6.0)):
            if drop and tid in drop(t):
                continue
            for cam in visible(pos, p, rmax):
                obs.append({"t": t, "camera": cam, "tag_id": tid, "p_local": p + d, "yaw": yaw,
                            "p_rel": p - pos, "range": float(np.linalg.norm(p - pos))})
        cmd = core.update(t, pos + d, obs)
        if cmd.mode_request:
            land_t = t
            break
        pos = pos + dt * (cmd.vel - u)
        t += dt
    return pos, land_t


def states(core):
    return [e["to"] for e in core.events if e["event"] == "transition"]


def test_nominal_hard_switch_lands_over_tag():
    core = HimatCore(Params(), LAYOUT, HardSwitch(), "hard_switch")
    pos, t_land = fly(core, np.array([0.0, 0.0, 3.0 + Z_TAG]))
    assert t_land is not None
    assert states(core) == ["SEARCH_GUIDANCE", "APPROACH", "HANDOFF", "ALIGN", "DESCEND", "LAND"]
    assert np.linalg.norm(pos[:2] - P_L[:2]) < 0.10
    assert pos[2] - Z_TAG == pytest.approx(Params().h_land, abs=0.03)
    ev = next(e for e in core.events if e["event"] == "handoff_done")
    assert ev["innovation_m"] == pytest.approx(0.0, abs=1e-9)   # perfect b and perfect observations


def test_prediction_both_frames():
    core = HimatCore(Params(), LAYOUT, HardSwitch())
    core.start(0.0, np.array([0, 0, 3.0]), math.pi / 2)
    core.G.add(0.0, P_G, YAW_G)
    p_tf, p_enu = core.predictions()
    assert np.allclose(p_tf, P_L) and np.allclose(p_enu, P_L)
    core.G.yaw = math.radians(10)            # guidance yaw error rotates only the tag-frame prediction
    p_tf, p_enu = core.predictions()
    assert np.allclose(p_enu, P_L)
    assert np.linalg.norm(p_tf[:2] - P_L[:2]) == pytest.approx(2 * 2 * math.sin(math.radians(5)), abs=1e-6)


def test_landing_tag_lost_then_reacquired():
    core = HimatCore(Params(), LAYOUT, HardSwitch())
    hide = lambda t: {1} if 15 < t < 18 else set()           # noqa: E731
    pos, t_land = fly(core, np.array([0.0, 0.0, 3.0 + Z_TAG]), drop=hide)
    s = states(core)
    assert "LOST_LANDING" in s and s[-1] == "LAND"
    assert np.linalg.norm(pos[:2] - P_L[:2]) < 0.10


def test_landing_tag_lost_for_good_aborts():
    core = HimatCore(Params(t_lost_landing_max=5.0), LAYOUT, HardSwitch())
    hide = lambda t: {1} if t > 15 else set()                # noqa: E731
    pos, t_land = fly(core, np.array([0.0, 0.0, 3.0 + Z_TAG]), drop=hide)
    assert states(core)[-1] in ("ABORT", "LAND")
    assert "BACKOFF" in states(core)
    assert any(e.get("reason") in ("landing_lost_timeout", "target_tag_lost_below_h_commit", "backoff_limit")
               for e in core.events)



def test_search_timeout_without_tags():
    core = HimatCore(Params(t_search_max=5.0), LAYOUT, HardSwitch())
    pos, t_land = fly(core, np.array([0.0, 0.0, 3.0 + Z_TAG]), drop=lambda t: {0, 1})
    assert states(core)[-1] == "ABORT" and t_land == pytest.approx(5.05, abs=0.1)
    assert 0.5 < pos[1] < 1.6 and abs(pos[0]) < 1e-6          # advanced north along the approach


def test_search_advance_acquires_far_guidance_tag():
    # start 3 m further back: guidance tag 15 m ahead, beyond the 13 m synthetic range
    core = HimatCore(Params(), LAYOUT, HardSwitch())
    pos, t_land = fly(core, np.array([0.0, -3.0, 3.0 + Z_TAG]))
    assert states(core)[:2] == ["SEARCH_GUIDANCE", "APPROACH"] and states(core)[-1] == "LAND"
    assert np.linalg.norm(pos[:2] - P_L[:2]) < 0.10


# ---------------------------------------------------------------- perception-aware handoff
from himat_control.handoff import PerceptionAware  # noqa: E402


def max_target_step(core_states):
    return max(np.linalg.norm(a[:2] - b[:2]) for a, b in zip(core_states, core_states[1:]))


def fly_record(core, pos, **kw):
    targets = []
    orig = core.update

    def upd(t, p, obs=()):
        c = orig(t, p, obs)
        if core.state == "HANDOFF" or (targets and core.state == "ALIGN" and len(targets) < 400):
            targets.append(c.target.copy())
        return c
    core.update = upd
    pos, t_land = fly(core, pos, **kw)
    return pos, t_land, targets


def test_perception_aware_nominal_blends_without_jump():
    core = HimatCore(Params(), LAYOUT, PerceptionAware(), "perception_aware")
    pos, t_land, targets = fly_record(core, np.array([0.0, 0.0, 3.0 + Z_TAG]))
    assert t_land is not None and states(core)[-1] == "LAND"
    ev = {e["event"]: e for e in core.events}
    assert "blend_start" in ev and ev["handoff_done"]["n_rejected"] == 0
    assert np.linalg.norm(pos[:2] - P_L[:2]) < 0.10


def test_perception_aware_wrong_layout_rejects_then_times_out():
    # surveyed b is off by 1.0 m: every landing observation fails the gate
    bad = dict(LAYOUT, b_tagframe_m=[1.0, -2.0, 0.0], b_enu_m=[1.0, -2.0, 0.0])
    core = HimatCore(Params(), bad, PerceptionAware(n_rej=5, t_max=4.0))
    pos, t_land = fly(core, np.array([0.0, 0.0, 3.0 + Z_TAG]))
    kinds = [e["event"] for e in core.events]
    assert "handoff_inconsistent" in kinds and "handoff_timeout" in kinds
    assert states(core)[-1] == "LAND" and np.linalg.norm(pos[:2] - P_L[:2]) < 0.10


def test_perception_aware_smooth_target_vs_hard_switch_with_b_error():
    # 0.3 m surveyed-b error (inside the gate): hard switch jumps, perception-aware blends
    bad = dict(LAYOUT, b_tagframe_m=[0.3, -2.0, 0.0], b_enu_m=[0.3, -2.0, 0.0])
    pa = HimatCore(Params(), bad, PerceptionAware(kappa=6.0))
    _, _, t_pa = fly_record(pa, np.array([0.0, 0.0, 3.0 + Z_TAG]))
    hs = HimatCore(Params(), bad, HardSwitch())
    _, _, t_hs = fly_record(hs, np.array([0.0, 0.0, 3.0 + Z_TAG]))
    jump_hs = next(e for e in hs.events if e["event"] == "handoff_done")["setpoint_jump_m"]
    assert jump_hs == pytest.approx(0.3, abs=0.05)
    assert max_target_step(t_pa) < 0.05          # 0.3 m spread over T_b = 2 s at 20 Hz


# ---------------------------------------------------------------- EKF-frame drift (M3 finding)
@pytest.mark.parametrize("ff", [False, True])
def test_drifting_frame_lag_removed_by_feedforward(ff):
    u = (0.07, 0.0)                                    # 7 cm/s apparent drift, as measured under G1
    core = HimatCore(Params(ff_enable=ff), LAYOUT, HardSwitch())
    pos, t_land = fly(core, np.array([0.0, 0.0, 3.0 + Z_TAG]), drift=u)
    assert t_land is not None and states(core)[-1] == "LAND"
    err = float(np.linalg.norm(pos[:2] - P_L[:2]))   # true error at LAND entry
    if ff:
        assert err < 0.02
    else:
        assert err == pytest.approx(0.07 / 0.8, abs=0.02)      # P-only lag u / kp


def test_cv_track_estimates_apparent_velocity():
    from himat_control.core import TagTrack
    tr = TagTrack(0.3)
    for k in range(200):
        t = 0.02 * k
        tr.add(t, np.array([0.05 * t, -0.03 * t, 0.0]), 0.0, rng=2.0)
    assert np.allclose(tr.vel()[:2], [0.05, -0.03], atol=0.005)
    assert np.allclose(tr.pos_at(5.0)[:2], [0.25, -0.15], atol=0.01)


def test_backoff_recovers_after_temporary_landing_loss():
    """Landing tag hidden 15-25 s (above h_commit): hold, BACKOFF along the tag line, APPROACH again, land."""
    core = HimatCore(Params(), LAYOUT, HardSwitch())
    hide = lambda t: {1} if 15 < t < 25 else set()          # noqa: E731
    pos, t_land = fly(core, np.array([0.0, 0.0, 3.0 + Z_TAG]), drop=hide)
    s = states(core)
    assert "BACKOFF" in s and s[-1] == "LAND"
    i = s.index("BACKOFF")
    assert s[i + 1] == "APPROACH"
    assert np.linalg.norm(pos[:2] - P_L[:2]) < 0.10


def test_backoff_distance_from_geometry():
    lay = dict(LAYOUT, front_tilt_deg=37.0, front_vfov_deg=53.13, guidance_black_edge_m=0.75)
    core = HimatCore(Params(h_app=3.0, backoff_margin_deg=8.0, backoff_extra_m=0.3), lay, HardSwitch())
    exp = 3.0 / math.tan(math.radians(37.0 + 53.13 / 2 - 8.0)) + 0.375 + 0.3
    assert abs(core.d_back - exp) < 1e-9


def test_speed_profile_and_slew_limit():
    core = HimatCore(Params(), LAYOUT, HardSwitch())
    assert abs(core.v_profile(10.0) - 1.75) < 1e-9 and abs(core.v_profile(1.0) - 0.5) < 1e-9
    assert 0.5 < core.v_profile(3.75) < 1.75
    core.start(0.0, np.array([0.0, 0.0, 3.0 + Z_TAG]), math.pi / 2)
    prev = np.zeros(2)
    for k in range(1, 40):
        t = 0.05 * k
        obs = [{"t": t, "camera": "front", "tag_id": 0, "p_local": P_G, "yaw": YAW_G,
                "p_rel": P_G - np.array([0, 0, 3.0 + Z_TAG]), "range": 12.0}]
        cmd = core.update(t, np.array([0.0, 0.0, 3.0 + Z_TAG]), obs)
        assert np.linalg.norm(cmd.vel[:2] - prev) <= core.P.a_max_xy * 0.05 + 1e-9
        prev = cmd.vel[:2]


def test_large_only_lands_on_prediction():
    core = HimatCore(Params(use_landing=False), LAYOUT, HardSwitch())
    pos, t_land = fly(core, np.array([0.0, 0.0, 3.0 + Z_TAG]))
    s = states(core)
    assert "HANDOFF" not in s and s[-1] == "LAND"
    assert np.linalg.norm(pos[:2] - P_L[:2]) < 0.10


def test_small_only_waypoint_then_landing_tag():
    core = HimatCore(Params(use_guidance=False), LAYOUT, HardSwitch())
    core.set_waypoint(P_L[:2] + np.array([0.4, -0.3]))          # survey error
    pos, t_land = fly(core, np.array([0.0, 0.0, 3.0 + Z_TAG]))
    s = states(core)
    assert s[-1] == "LAND" and "APPROACH" not in s
    assert np.linalg.norm(pos[:2] - P_L[:2]) < 0.10


def test_small_only_spiral_finds_tag_after_large_survey_error():
    core = HimatCore(Params(use_guidance=False), LAYOUT, HardSwitch())
    core.set_waypoint(P_L[:2] + np.array([1.5, 0.0]))           # tag outside the down view at the waypoint
    pos, t_land = fly(core, np.array([0.0, 0.0, 3.0 + Z_TAG]), t_end=300.0)
    assert any(e["event"] == "waypoint_arrived" for e in core.events)
    assert states(core)[-1] == "LAND"
    assert np.linalg.norm(pos[:2] - P_L[:2]) < 0.10


def test_large_only_bridges_descent_when_guidance_leaves_view():
    """Over the landing tag the guidance tag leaves both views below ~2.4 m (0.65 m pad): the CV track + b
    bridges the rest of DESCEND (approved large-only definition)."""
    core = HimatCore(Params(use_landing=False, bridge_descend=True), LAYOUT, HardSwitch())
    state = {"z": 3.0}

    def hide(t):
        return {0} if (core.state == "DESCEND" and core.t_now is not None and
                       core.status.get("h", 3.0) < 2.4) else set()
    pos, t_land = fly(core, np.array([0.0, 0.0, 3.0 + Z_TAG]), drop=hide)
    s = states(core)
    assert s[-1] == "LAND" and "LOST_LANDING" not in s and "BACKOFF" not in s
    assert any(e["event"] == "descend_bridge_on_track" for e in core.events)
    assert np.linalg.norm(pos[:2] - P_L[:2]) < 0.10
