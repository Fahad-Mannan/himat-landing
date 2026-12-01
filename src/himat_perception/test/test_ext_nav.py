"""M6 tag external nav (pure logic)."""
import numpy as np
import pytest

from himat_perception.ext_nav import ExtNavParams, TagExtNav

LAYOUT = {"guidance": {"id": 0}, "landing": {"id": 1}, "b_enu_m": [0.0, -0.65, 0.0]}


def obs(cam, tid, p_tag_local, p_vehicle, rng=5.0):
    p_tag_local, p_vehicle = np.asarray(p_tag_local, float), np.asarray(p_vehicle, float)
    return {"camera": cam, "tag_id": tid, "p_local": p_tag_local.tolist(),
            "p_rel_level": (p_tag_local - p_vehicle).tolist(), "range_m": rng}


def test_activation_and_no_jump():
    nav = TagExtNav(LAYOUT, ExtNavParams(n_activate=5, t_switch_after_s=0.5))
    g = np.array([0.3, 8.0, 0.0])                       # guidance tag in the (GPS-based) local frame
    for i in range(4):
        p, s, ev = nav.update(0.1 * i, [obs("front", 0, g, [0, 0, 4])])
        assert p is None and not ev
    p, s, ev = nav.update(0.4, [obs("front", 0, g, [0, 0.5, 4])])
    assert ev[0]["event"] == "ext_nav_map_frozen" and nav.active
    assert np.allclose(p, [0, 0.5, 4])                  # same frame as the EKF at activation: no jump
    assert np.allclose(nav.map[1], g + [0, -0.65, 0])
    assert not nav.want_switch(0.6) and nav.want_switch(0.95) and not nav.want_switch(1.2)


def test_gps_error_after_freeze_does_not_enter():
    nav = TagExtNav(LAYOUT, ExtNavParams(n_activate=3))
    g = np.array([0.0, 8.0, 0.0])
    for i in range(3):
        nav.update(0.1 * i, [obs("front", 0, g, [0, 0, 4])])
    # later the EKF local frame drifts by 1 m (GPS): p_local of the tag shifts, but p_rel_level is attitude-only
    v_true = np.array([0.0, 7.0, 2.0])
    o = obs("down", 1, g + [0, -0.65, 0], v_true, rng=2.0)
    o["p_local"] = (np.asarray(o["p_local"]) + [1.0, 0, 0]).tolist()
    p, s, _ = nav.update(5.0, [o])
    assert np.allclose(p, v_true)


def test_weighting_prefers_down_close():
    nav = TagExtNav(LAYOUT, ExtNavParams(n_activate=1))
    g = np.array([0.0, 8.0, 0.0])
    nav.update(0.0, [obs("front", 0, g, [0, 0, 4])])
    a = obs("front", 0, g, [0.2, 7.5, 2])
    a["range_m"] = 3.0
    b = obs("down", 1, g + [0, -0.65, 0], [0.0, 7.5, 2], rng=2.0)
    p, s, _ = nav.update(1.0, [a, b])
    assert abs(p[0]) < 0.1 and s < nav.sigma("down", 2.0)
