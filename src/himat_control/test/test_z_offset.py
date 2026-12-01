"""Field finding 2026-11-30: on the real drone LOCAL_POSITION_NED z is +7.1 / +10.2 m on the ground at arming (EKF
origin vs baro), not ~0 as in SITL. These tests reproduce a 7-10 m origin offset in the kinematic test vehicle.
local z = true z + OFF for the vehicle AND for every tag observation (p_local), exactly as on the drone."""
import math

import numpy as np
import pytest

from himat_control.core import HimatCore, Params
from himat_control.handoff import HardSwitch

from test_core import LAYOUT, P_G, P_L, YAW_G, Z_TAG, states, visible

GROUND_TRUE = Z_TAG + float(LAYOUT["vehicle_rest_height_m"])   # base_link true z on the ground (tag plane = ground)


def fly_off(core, pos, off, z_ground, t_end=200.0, dt=0.05, drop=None):
    """Like test_core.fly, with a constant vertical offset of the local frame. Returns (true pos, land t, min true z
    while no tag was visible)."""
    o = np.array([0.0, 0.0, off])
    t = 0.0
    core.start(t, pos + o, math.pi / 2, z_ground=z_ground)
    land_t, zmin_blind = None, np.inf
    while t < t_end:
        obs = []
        for tid, p, yaw, rmax in ((0, P_G, YAW_G, 13.0), (1, P_L, 0.0, 6.0)):
            if drop and tid in drop(t):
                continue
            for cam in visible(pos, p, rmax):
                obs.append({"t": t, "camera": cam, "tag_id": tid, "p_local": p + o, "yaw": yaw,
                            "p_rel": p - pos, "range": float(np.linalg.norm(p - pos))})
        if not obs and core.G.p is None:
            zmin_blind = min(zmin_blind, pos[2])
        cmd = core.update(t, pos + o, obs)
        if cmd.mode_request:
            land_t = t
            break
        pos = pos + dt * cmd.vel
        t += dt
    return pos, land_t, zmin_blind


HIDE_FIRST_3S = (lambda t: {0, 1} if t < 3.0 else set())


@pytest.mark.parametrize("off", [7.1, 10.2])
def test_old_rule_descends_toward_ground_before_the_first_tag(off):
    """Reproduces the hazard: without a ground reference the default tag plane is z = -rest_h in the OFFSET frame, so
    SEARCH commands a descent of ~off metres; in 3 s without tags the vehicle loses 1.5 m."""
    core = HimatCore(Params(), LAYOUT, HardSwitch())
    start = np.array([0.0, 0.0, 3.0 + Z_TAG])
    _, _, zmin = fly_off(core, start.copy(), off, z_ground=None, drop=HIDE_FIRST_3S)
    assert start[2] - zmin > 1.0


@pytest.mark.parametrize("off", [0.0, 7.1, 10.2])
def test_ground_reference_holds_height_and_lands_as_without_offset(off):
    ref = HimatCore(Params(), LAYOUT, HardSwitch())
    p_ref, t_ref, _ = fly_off(ref, np.array([0.0, 0.0, 3.0 + Z_TAG]), 0.0, z_ground=GROUND_TRUE, drop=HIDE_FIRST_3S)
    core = HimatCore(Params(), LAYOUT, HardSwitch())
    start = np.array([0.0, 0.0, 3.0 + Z_TAG])
    p, t_land, zmin = fly_off(core, start.copy(), off, z_ground=GROUND_TRUE + off, drop=HIDE_FIRST_3S)
    assert start[2] - zmin < 0.05                                   # no descent while blind
    assert states(core) == states(ref) == ["SEARCH_GUIDANCE", "APPROACH", "HANDOFF", "ALIGN", "DESCEND", "LAND"]
    assert np.allclose(p, p_ref, atol=1e-6) and t_land == pytest.approx(t_ref)


@pytest.mark.parametrize("off", [7.1, 10.2])
def test_tracked_descent_unaffected_by_offset(off):
    P = dict(tracked_descent=True)
    ref = HimatCore(Params(**P), LAYOUT, HardSwitch())
    p_ref, t_ref, _ = fly_off(ref, np.array([0.0, 0.0, 3.0 + Z_TAG]), 0.0, z_ground=GROUND_TRUE)
    core = HimatCore(Params(**P), LAYOUT, HardSwitch())
    p, t_land, _ = fly_off(core, np.array([0.0, 0.0, 3.0 + Z_TAG]), off, z_ground=GROUND_TRUE + off)
    assert "TRACKED_DESCENT" in states(core) and states(core) == states(ref)
    assert np.allclose(p, p_ref, atol=1e-6)
    e = [x for x in core.events if x["event"] == "tracked_descent_end"][0]
    assert e["reason"] == "td_height"
