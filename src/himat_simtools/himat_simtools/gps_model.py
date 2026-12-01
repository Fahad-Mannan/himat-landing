"""Seeded horizontal GPS error process (pure numpy; unit-tested). SITL use only.

First-order Gauss-Markov per axis on a fixed sim-time grid (dt), so a (seed, level) pair gives the
same error sequence in sim time for every method (paired runs):
    e[k+1] = a e[k] + sigma sqrt(1 - a^2) w[k],  a = exp(-dt / tau),  e[0] ~ N(0, sigma^2)
Optional step glitches (G2): Poisson arrivals with mean interval glitch_every_s, magnitude glitch_m in a
random direction, lasting glitch_s.
"""
from __future__ import annotations

import hashlib
import math

import numpy as np


def derive_seed(run_seed: int, level: str, stream: str = "flight") -> int:
    h = hashlib.sha256(f"{run_seed}:{level}:{stream}".encode()).hexdigest()
    return int(h[:8], 16)


class GpsErrorProcess:
    def __init__(self, sigma_h, tau, seed, dt=0.2, glitch_m=0.0, glitch_s=0.0, glitch_every_s=0.0):
        self.sigma, self.tau, self.dt = float(sigma_h), float(tau), float(dt)
        self.a = math.exp(-dt / tau) if tau > 0 else 0.0
        self.rng = np.random.default_rng(seed)
        self.e = self.rng.normal(0.0, self.sigma, 2) if self.sigma > 0 else np.zeros(2)
        self.k = 0
        self.g_m, self.g_s, self.g_every = glitch_m, glitch_s, glitch_every_s
        self.g_vec = np.zeros(2)
        self.g_until = -1

    def _step(self):
        self.e = self.a * self.e + self.sigma * math.sqrt(1 - self.a ** 2) * self.rng.normal(0.0, 1.0, 2)
        if self.g_every > 0:
            u = self.rng.uniform()                        # always drawn: keeps streams aligned
            ang = self.rng.uniform(0, 2 * math.pi)
            if self.k >= self.g_until and u < self.dt / self.g_every:
                self.g_vec = self.g_m * np.array([math.cos(ang), math.sin(ang)])
                self.g_until = self.k + int(round(self.g_s / self.dt))
            if self.k >= self.g_until:
                self.g_vec = np.zeros(2)
        self.k += 1

    def at(self, t: float) -> np.ndarray:
        """Error [east, north] in metres at sim time t (advances the process to floor(t/dt))."""
        k_target = int(math.floor(t / self.dt))
        while self.k < k_target:
            self._step()
        return self.e + self.g_vec

    def glitch_active(self) -> bool:
        return bool(np.any(self.g_vec))


def metres_to_deg(north_m, east_m, lat_deg):
    """Offsets in degrees for SIM_GPS_GLITCH_X (lat) / _Y (lon), WGS84 radii at lat."""
    a, e2 = 6378137.0, 6.69437999014e-3
    s = math.sin(math.radians(lat_deg))
    rm = a * (1 - e2) / (1 - e2 * s * s) ** 1.5
    rn = a / math.sqrt(1 - e2 * s * s)
    return math.degrees(north_m / rm), math.degrees(east_m / (rn * math.cos(math.radians(lat_deg))))
