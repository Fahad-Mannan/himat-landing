"""Tag-anchored external navigation (pure Python, no ROS; reused by the field app). M6 GPS-free mode.

Idea (proposal 2026-11-28, the project notes file): GPS brings the vehicle into guidance-tag range. When the guidance tag
(ID 0) has been seen by the front camera n_activate times within t_activate_window_s, the TAG MAP is frozen in
the current local (EKF) frame:
    map[guidance] = median of its recent local-frame observations
    map[landing]  = map[guidance] + b_enu             (surveyed pad geometry, same prior as the handoff)
From then on every tag observation gives a vehicle position independent of GPS:
    p_vehicle = map[id] - p_rel_level                 (p_rel_level = R_level(t_img) @ p_body, attitude only)
Several tags in one image -> weighted mean (weights 1/sigma^2, sigma grows with range and is smaller for the
down camera). Because the map is frozen in the frame the EKF is in at activation, switching the EKF source to
external nav causes no position jump; afterwards GPS no longer enters the position (the sim disables it).
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass

import numpy as np


@dataclass
class ExtNavParams:
    n_activate: int = 10            # front-camera guidance observations needed to freeze the map
    t_activate_window_s: float = 2.0
    t_switch_after_s: float = 1.0   # publish this long before asking the EKF to switch source
    sigma0_m: float = 0.02          # position sigma model: sigma0 + k * range
    k_range_front: float = 0.012
    k_range_down: float = 0.006
    max_range_m: float = 12.0


class TagExtNav:
    def __init__(self, layout: dict, P: ExtNavParams | None = None):
        self.P = P or ExtNavParams()
        self.gid = int(layout["guidance"]["id"])
        self.lid = int(layout["landing"]["id"])
        self.b = np.asarray(layout["b_enu_m"], float)
        self.recent = deque()             # (t, p_local) of front-camera guidance observations
        self.map: dict[int, np.ndarray] | None = None
        self.t_active = None
        self.switch_requested = False

    @property
    def active(self) -> bool:
        return self.map is not None

    def sigma(self, cam: str, rng: float) -> float:
        k = self.P.k_range_down if cam == "down" else self.P.k_range_front
        return self.P.sigma0_m + k * rng

    def update(self, t: float, obs: list[dict]):
        """obs: dicts with camera, tag_id, p_local (3), p_rel_level (3), range_m. Returns
        (p_vehicle (3) or None, sigma_m or None, events list)."""
        ev = []
        if not self.active:
            for o in obs:
                if o["tag_id"] == self.gid and o["camera"] == "front":
                    self.recent.append((t, np.asarray(o["p_local"], float)))
            while self.recent and t - self.recent[0][0] > self.P.t_activate_window_s:
                self.recent.popleft()
            if len(self.recent) >= self.P.n_activate:
                g = np.median(np.array([p for _, p in self.recent]), axis=0)
                self.map = {self.gid: g, self.lid: g + self.b}
                self.t_active = t
                ev.append({"event": "ext_nav_map_frozen", "t": t, "guidance_local": g.round(4).tolist(),
                           "landing_local": (g + self.b).round(4).tolist(), "n_obs": len(self.recent)})
            else:
                return None, None, ev
        est, w = [], []
        for o in obs:
            if o["tag_id"] not in self.map or o["range_m"] > self.P.max_range_m:
                continue
            p = self.map[o["tag_id"]] - np.asarray(o["p_rel_level"], float)
            s = self.sigma(o["camera"], o["range_m"])
            est.append(p)
            w.append(1.0 / s ** 2)
        if not est:
            return None, None, ev
        w = np.array(w)
        p = (np.array(est) * w[:, None]).sum(0) / w.sum()
        return p, float(1.0 / np.sqrt(w.sum())), ev

    def want_switch(self, t: float) -> bool:
        if self.active and not self.switch_requested and t - self.t_active >= self.P.t_switch_after_s:
            self.switch_requested = True
            return True
        return False
