"""Tracked descent below h_land (pre-registered amendment 2026-11-29 20:31). Kinematic vehicle, synthetic tag
observations (same camera model as test_core). Every design limit is checked:
  * off by default: DESCEND -> LAND at h_land, unchanged
  * on: DESCEND -> TRACKED_DESCENT -> LAND; vertical command = -td_v_desc (0.5 m/s); horizontal |v| <= 0.15 m/s
  * height = min(EKF height, tag height at the last sighting - commanded descent since)
  * hand over to LAND at 0.30 m base_link above ground, or 2.0 s after the last landing-tag sighting
  * blind horizontal correction follows the track's drift estimate
"""
import math

import numpy as np
import pytest

from himat_control.core import HimatCore, Params
from himat_control.handoff import HardSwitch

from test_core import LAYOUT, P_G, P_L, YAW_G, Z_TAG, states, visible


def fly_rec(core, pos, t_end=200.0, dt=0.05, drift=(0.0, 0.0), bias_z=None, hide_landing_below=None):
    """Like test_core.fly, but records every command. bias_z(t, h_true) = EKF height error (e.g. ground effect);
    hide_landing_below = true base_link height above the tag below which the landing tag is not detected."""
    t = 0.0
    u = np.array([drift[0], drift[1], 0.0])
    core.start(t, pos, math.pi / 2)
    rec = []
    while t < t_end:
        h_true = pos[2] - Z_TAG
        bz = 0.0 if bias_z is None else bias_z(t, h_true)
        d = u * t + np.array([0.0, 0.0, bz])
        obs = []
        for tid, p, yaw, rmax in ((0, P_G, YAW_G, 13.0), (1, P_L, 0.0, 6.0)):
            if tid == 1 and hide_landing_below is not None and h_true < hide_landing_below:
                continue
            for cam in visible(pos, p, rmax):
                obs.append({"t": t, "camera": cam, "tag_id": tid, "p_local": p + d, "yaw": yaw,
                            "p_rel": p - pos, "range": float(np.linalg.norm(p - pos))})
        cmd = core.update(t, pos + d, obs)
        rec.append({"t": t, "state": core.state, "vel": cmd.vel.copy(), "h_true": h_true, "pos": pos.copy(),
                    "req": cmd.mode_request})
        if cmd.mode_request:
            break
        pos = pos + dt * (cmd.vel - u)
        t += dt
    return pos, rec


def td_params(**kw):
    return Params(h_app=3.0, tracked_descent=True, **kw)


def test_off_by_default_hands_over_at_h_land():
    assert Params().tracked_descent is False
    core = HimatCore(Params(h_app=3.0), LAYOUT, HardSwitch(), "hard_switch")
    pos, rec = fly_rec(core, np.array([0.0, 0.0, 3.0 + Z_TAG]))
    assert states(core)[-2:] == ["DESCEND", "LAND"]
    assert "TRACKED_DESCENT" not in states(core)
    assert pos[2] - Z_TAG == pytest.approx(Params().h_land, abs=0.03)


def test_tracked_descent_limits_and_handover_height():
    P = td_params()
    core = HimatCore(P, LAYOUT, HardSwitch(), "hard_switch")
    pos, rec = fly_rec(core, np.array([0.0, 0.0, 3.0 + Z_TAG]))
    assert states(core)[-3:] == ["DESCEND", "TRACKED_DESCENT", "LAND"]
    td = [r for r in rec if r["state"] == "TRACKED_DESCENT" and r["req"] is None]
    assert len(td) > 5
    assert all(r["vel"][2] == pytest.approx(-0.5) for r in td)                      # LAND_SPEED
    assert max(float(np.linalg.norm(r["vel"][:2])) for r in td) <= 0.15 + 1e-9      # cap
    # entered at h_land, left at 0.30 m base_link above GROUND (tag plane 0.008 m above ground)
    start = next(e for e in core.events if e["event"] == "tracked_descent_start")
    end = next(e for e in core.events if e["event"] == "tracked_descent_end")
    assert start["h"] <= P.h_land and start["h"] > P.h_land - 0.05
    assert end["reason"] in ("td_height", "td_blind_timeout")
    h_ground_at_land = pos[2] - Z_TAG + P.td_tag_thickness
    assert h_ground_at_land == pytest.approx(0.30, abs=0.03)
    assert np.linalg.norm(pos[:2] - P_L[:2]) < 0.05


def test_blind_timeout_2s_after_last_sighting():
    """At 0.5 m/s the tag-height estimate reaches 0.30 m within ~1 s of the last sighting, so the 2.0 s timer is a
    backstop. To exercise it: slow commanded descent (0.2 m/s), very low height threshold, tag lost at TD entry."""
    P = td_params(td_h_handover=0.05, td_v_desc=0.2)
    core = HimatCore(P, LAYOUT, HardSwitch(), "hard_switch")
    pos, rec = fly_rec(core, np.array([0.0, 0.0, 3.0 + Z_TAG]), hide_landing_below=0.79)
    end = next(e for e in core.events if e["event"] == "tracked_descent_end")
    assert end["reason"] == "td_blind_timeout"
    t_last = core.L.t_last
    t_land = rec[-1]["t"]
    assert t_land - t_last == pytest.approx(2.0, abs=0.06)


def test_height_rule_fires_before_timeout_when_blind_low():
    P = td_params()
    core = HimatCore(P, LAYOUT, HardSwitch(), "hard_switch")
    pos, rec = fly_rec(core, np.array([0.0, 0.0, 3.0 + Z_TAG]), hide_landing_below=0.6)
    end = next(e for e in core.events if e["event"] == "tracked_descent_end")
    assert end["reason"] == "td_height"
    assert rec[-1]["t"] - core.L.t_last < 2.0
    assert pos[2] - Z_TAG + P.td_tag_thickness == pytest.approx(0.30, abs=0.03)


@pytest.mark.parametrize("bias, which", [(+0.15, "tag"), (-0.15, "ekf")])
def test_conservative_height_min_of_ekf_and_tag(bias, which):
    """Ground effect: after the last sighting the EKF (baro) height reads 0.15 m high (or low). The LOWER estimate
    must be used, so the hand-over never happens later than the true 0.30 m (and with an EKF reading low, earlier)."""
    P = td_params()
    core = HimatCore(P, LAYOUT, HardSwitch(), "hard_switch")
    blind_below = 0.6
    # ground effect builds up over the last 0.3 m (a ramp, not a step; the step case is test_height_step_...)
    pos, rec = fly_rec(core, np.array([0.0, 0.0, 3.0 + Z_TAG]), hide_landing_below=blind_below,
                       bias_z=lambda t, h: bias * min(max((blind_below - h) / 0.3, 0.0), 1.0))
    end = next(e for e in core.events if e["event"] == "tracked_descent_end")
    h_true_ground = pos[2] - Z_TAG + P.td_tag_thickness
    if which == "tag":                                   # EKF high: the tag estimate (lower) decides
        assert end["h_est"] == pytest.approx(end["h_tag_est"]) and end["h_ekf"] > end["h_tag_est"]
        assert h_true_ground == pytest.approx(0.30, abs=0.03)
    else:                                                # EKF low: the EKF (lower) decides -> earlier, never later
        assert end["h_est"] == pytest.approx(end["h_ekf"]) and end["h_ekf"] < end["h_tag_est"]
        assert h_true_ground >= 0.30 - 0.03


def test_blind_correction_follows_drift_and_is_capped():
    """EKF frame drift 0.05 m/s east: in the blind part the command follows the track's drift estimate (the vehicle
    must move WITH the frame to stay over the tag), and never exceeds 0.15 m/s."""
    P = td_params()
    core = HimatCore(P, LAYOUT, HardSwitch(), "hard_switch")
    pos, rec = fly_rec(core, np.array([0.0, 0.0, 3.0 + Z_TAG]), drift=(0.05, 0.0), hide_landing_below=0.6)
    blind = [r for r in rec if r["state"] == "TRACKED_DESCENT" and r["req"] is None and r["t"] > core.L.t_last + 0.1]
    assert blind, "no blind tracked-descent samples"
    vx = np.array([r["vel"][0] for r in blind])
    assert np.all(vx > 0.02)                                                       # follows the eastward drift
    assert max(float(np.linalg.norm(r["vel"][:2])) for r in rec if r["state"] == "TRACKED_DESCENT") <= 0.15 + 1e-9
    assert np.linalg.norm(pos[:2] - P_L[:2]) < 0.06                                # stays over the tag (true frame)


def test_large_only_never_uses_tracked_descent():
    """No landing tag -> nothing to track: large-only keeps the plain LAND hand-over even with the flag on."""
    P = Params(h_app=3.0, tracked_descent=True, use_landing=False, bridge_descend=True)
    core = HimatCore(P, LAYOUT, HardSwitch(), "large_only")
    fly_rec(core, np.array([0.0, 0.0, 3.0 + Z_TAG]))
    assert "TRACKED_DESCENT" not in states(core)


# ---- touchdown guard (Fahad 2026-11-29): ground contact before the LAND request
def fly_ground(core, pos, ground_h, t_end=200.0, dt=0.05, stall=None, drift=(0.0, 0.0)):
    """Kinematic flight with a GROUND (or obstacle) at base_link height ground_h above the tag plane: the vehicle cannot
    descend below it (it is resting on the ground). stall = (t0, t1): vertical motion blocked in that interval only.
    The height estimates are unaware of the contact (worst case: both read too high)."""
    t = 0.0
    u = np.array([drift[0], drift[1], 0.0])
    core.start(t, pos, math.pi / 2)
    rec, t_contact = [], None
    while t < t_end:
        d = u * t
        obs = []
        for tid, p, yaw, rmax in ((0, P_G, YAW_G, 13.0), (1, P_L, 0.0, 6.0)):
            for cam in visible(pos, p, rmax):
                obs.append({"t": t, "camera": cam, "tag_id": tid, "p_local": p + d, "yaw": yaw,
                            "p_rel": p - pos, "range": float(np.linalg.norm(p - pos))})
        cmd = core.update(t, pos + d, obs)
        rec.append({"t": t, "state": core.state, "vel": cmd.vel.copy(), "req": cmd.mode_request,
                    "zero_first": cmd.zero_first, "h": pos[2] - Z_TAG})
        if cmd.mode_request:
            break
        new = pos + dt * (cmd.vel - u)
        blocked = stall is not None and stall[0] <= t <= stall[1]
        if new[2] - Z_TAG < ground_h or blocked:
            if t_contact is None and not blocked:
                t_contact = t
            new[2] = max(pos[2], Z_TAG + ground_h) if not blocked else pos[2]
        pos = new
        t += dt
    return pos, rec, t_contact


def test_touchdown_guard_fires_on_early_ground_contact():
    """Contact at 0.55 m (above the 0.30 m hand-over). The height rule is made unreachable (td_h_handover 0.0 and
    the blind timer long), so only the guard can stop the descent: LAND within 0.3 s + one cycle of contact, with
    zero velocity, zero_first set, and the horizontal command never above 0.15 m/s before that."""
    P = td_params(td_h_handover=0.0, td_t_blind_max=60.0)
    core = HimatCore(P, LAYOUT, HardSwitch(), "hard_switch")
    pos, rec, t_contact = fly_ground(core, np.array([0.0, 0.0, 3.0 + Z_TAG]), ground_h=0.55)
    end = next(e for e in core.events if e["event"] == "tracked_descent_end")
    assert end["reason"] == "td_touchdown_guard" and abs(end["vz_mean_guard"]) < 0.10
    last = rec[-1]
    assert last["req"] == "LAND" and last["zero_first"] and np.allclose(last["vel"], 0.0)
    assert t_contact is not None and last["t"] - t_contact <= 0.30 + 0.05 + 1e-9
    td = [r for r in rec if r["state"] == "TRACKED_DESCENT"]
    assert max(float(np.linalg.norm(r["vel"][:2])) for r in td) <= 0.15 + 1e-9


def test_touchdown_guard_no_false_trigger_in_normal_descent():
    """Normal tracked descents (no contact): the guard never fires, the height rule does (also with frame drift and
    with the tag lost at 0.6 m)."""
    for kw in ({}, {"drift": (0.05, 0.0)}, {"hide_landing_below": 0.6}):
        core = HimatCore(td_params(), LAYOUT, HardSwitch(), "hard_switch")
        fly_rec(core, np.array([0.0, 0.0, 3.0 + Z_TAG]), **kw)
        end = next(e for e in core.events if e["event"] == "tracked_descent_end")
        assert end["reason"] == "td_height", kw


def test_touchdown_guard_needs_the_full_window():
    """A vertical stall shorter than 0.3 s (0.2 s) does not fire the guard; the descent continues to the height rule."""
    P = td_params()
    core = HimatCore(P, LAYOUT, HardSwitch(), "hard_switch")
    pos, rec, _ = fly_ground(core, np.array([0.0, 0.0, 3.0 + Z_TAG]), ground_h=-1.0, stall=None)
    t_td = next(e["t"] for e in core.events if e["event"] == "tracked_descent_start")
    core = HimatCore(P, LAYOUT, HardSwitch(), "hard_switch")
    pos, rec, _ = fly_ground(core, np.array([0.0, 0.0, 3.0 + Z_TAG]), ground_h=-1.0, stall=(t_td + 0.35, t_td + 0.55))
    end = next(e for e in core.events if e["event"] == "tracked_descent_end")
    assert end["reason"] == "td_height"


def test_zero_first_only_on_tracked_descent_exit():
    core = HimatCore(Params(h_app=3.0), LAYOUT, HardSwitch(), "hard_switch")       # flag off: plain LAND
    _, rec = fly_rec(core, np.array([0.0, 0.0, 3.0 + Z_TAG]))
    assert rec[-1]["req"] == "LAND" and not core.update.__self__._td_exit_now
    core = HimatCore(td_params(), LAYOUT, HardSwitch(), "hard_switch")
    pos, rec, _ = fly_ground(core, np.array([0.0, 0.0, 3.0 + Z_TAG]), ground_h=-1.0)
    assert rec[-1]["req"] == "LAND" and rec[-1]["zero_first"]



def test_height_step_can_fire_guard_early_which_is_safe():
    """Known limitation: an instantaneous +0.15 m EKF height jump during the descent cancels the measured descent over
    the 0.3 s window, so the guard fires and LAND is requested early (here at ~0.6 m). That is the safe direction (the
    previous blind-LAND behaviour from a lower height), never a missed LAND."""
    P = td_params()
    core = HimatCore(P, LAYOUT, HardSwitch(), "hard_switch")
    pos, rec = fly_rec(core, np.array([0.0, 0.0, 3.0 + Z_TAG]), hide_landing_below=0.6,
                       bias_z=lambda t, h: 0.15 if h < 0.6 else 0.0)
    end = next(e for e in core.events if e["event"] == "tracked_descent_end")
    assert end["reason"] == "td_touchdown_guard"
    assert rec[-1]["req"] == "LAND" and rec[-1]["h_true"] > P.td_h_handover
