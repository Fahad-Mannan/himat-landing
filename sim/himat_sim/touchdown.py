"""Touchdown detector from Gazebo ground truth (model-origin z and vertical speed).

Choice (documented): ground-truth z + vertical speed, not a contact sensor. Reasons:
  * the landing-gear collisions live inside the included iris_with_standoffs model; a contact
    sensor there would mean editing / re-vendoring that model;
  * z + vz works on any ground (plate, tag, grass) and uses the same ground-truth stream that
    the error computation already needs;
  * vz is differentiated from world-frame z (OdometryPublisher twist is in the body frame).
Rule: after the vehicle has been airborne (z - z_ground > airborne_z), touchdown is declared at
the first sample t0 such that |z - z_ground| <= z_tol and |vz| <= vz_tol holds continuously
over [t0, t0 + hold_s]. The reported touchdown time and position are those at t0.
"""
from __future__ import annotations

from dataclasses import dataclass, field


@dataclass
class TouchdownDetector:
    z_ground_m: float = 0.195
    z_tol_m: float = 0.05
    vz_tol_mps: float = 0.15
    hold_s: float = 0.5
    airborne_z_m: float = 0.5
    vz_window_s: float = 0.1

    airborne: bool = False
    touchdown: dict | None = None
    _cand: dict | None = None
    _hist: list = field(default_factory=list)

    @classmethod
    def from_config(cls, td: dict) -> "TouchdownDetector":
        return cls(**{k: td[k] for k in ("z_ground_m", "z_tol_m", "vz_tol_mps", "hold_s",
                                         "airborne_z_m") if k in td})

    def _vz(self, t: float, z: float) -> float | None:
        self._hist.append((t, z))
        while self._hist and t - self._hist[0][0] > self.vz_window_s:
            self._hist.pop(0)
        t0, z0 = self._hist[0]
        return None if t - t0 < 0.5 * self.vz_window_s else (z - z0) / (t - t0)

    def update(self, t: float, x: float, y: float, z: float) -> dict | None:
        """Feed one ground-truth sample; returns the touchdown dict once, when detected."""
        if self.touchdown is not None:
            return None
        vz = self._vz(t, z)
        dz = z - self.z_ground_m
        if dz > self.airborne_z_m:
            self.airborne = True
        if not self.airborne or vz is None:
            return None
        if abs(dz) <= self.z_tol_m and abs(vz) <= self.vz_tol_mps:
            if self._cand is None:
                self._cand = {"t": t, "x": x, "y": y, "z": z}
            elif t - self._cand["t"] >= self.hold_s:
                self.touchdown = self._cand
                return self.touchdown
        else:
            self._cand = None
        return None
