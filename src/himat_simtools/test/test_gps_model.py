import math

import numpy as np
import pytest

from himat_simtools.gps_model import GpsErrorProcess, derive_seed, metres_to_deg


def series(p, T, dt=0.2):
    return np.array([p.at(k * dt) for k in range(int(T / dt))])


def test_stationary_sigma_and_correlation_time():
    sig, tau = 0.45, 60.0
    runs = [series(GpsErrorProcess(sig, tau, s), 3000.0) for s in range(8)]
    x = np.concatenate([r[:, 0] for r in runs])
    assert np.std(x) == pytest.approx(sig, rel=0.15)
    r = runs[0][:, 0]
    lag = int(tau / 0.2)
    acf = np.corrcoef(r[:-lag], r[lag:])[0, 1]
    assert acf == pytest.approx(math.exp(-1), abs=0.15)


def test_paired_and_seed_derivation():
    s1, s2 = derive_seed(101, "G1"), derive_seed(101, "G1")
    assert s1 == s2 and s1 != derive_seed(101, "G2") and s1 != derive_seed(101, "G1", "survey")
    a = series(GpsErrorProcess(0.45, 60, s1), 120)
    b = GpsErrorProcess(0.45, 60, s1)
    b.at(37.3)                          # starting late gives the same value at the same sim time
    assert np.allclose(b.at(100.0), a[500])


def test_glitches_g2():
    p = GpsErrorProcess(0.0, 30.0, 7, glitch_m=3.0, glitch_s=10.0, glitch_every_s=120.0)
    s = series(p, 7200.0)
    mag = np.linalg.norm(s, axis=1)
    active = mag > 1e-9
    assert np.allclose(mag[active], 3.0)
    frac = active.mean()
    assert 0.03 < frac < 0.12           # ~10 s per ~130 s
    starts = np.sum(active[1:] & ~active[:-1])
    assert 30 < starts < 90


def test_m_to_deg():
    dlat, dlon = metres_to_deg(1.0, 1.0, -35.36)
    assert dlat == pytest.approx(1 / 110930, rel=0.01)
    assert dlon == pytest.approx(1 / (111320 * math.cos(math.radians(35.36))), rel=0.01)
