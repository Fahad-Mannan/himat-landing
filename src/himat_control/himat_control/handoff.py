"""Handoff strategies. Interface (called every control cycle while in HANDOFF):
    begin(t, pred_landing (3,) or None, meas_landing (3,))
    step(t, pred or None, meas or None, *, meas_raw, meas_n, r_pred, r_meas, b_len)
        -> (target_xy (2,), done: bool, info: dict)
pred  : landing-tag position predicted from the guidance tag via b (None if ID 0 not fresh)
meas  : smoothed landing-tag estimate from ID 1 (None if not fresh); meas_raw = latest raw observation,
        meas_n = observation count (a new observation arrives when it increases)
r_*   : camera-to-tag range of the latest guidance / landing observation [m]
Strategies may append dicts to self.pending_events ({"event": name, ...}); the core logs them.
"""
from __future__ import annotations

import math

import numpy as np


class HardSwitch:
    """(a) Old PX4 behaviour: on the first landing-tag detection the target jumps to it."""

    name = "hard_switch"

    def __init__(self, **_):
        self.pending_events = []

    def begin(self, t, pred, meas):
        self.t0 = t
        self.pred0 = None if pred is None else np.asarray(pred, float).copy()

    def step(self, t, pred, meas, **_):
        if meas is None:
            xy = (self.pred0 if self.pred0 is not None else np.zeros(3))[:2]
            return xy, False, {}
        info = {"innovation_m": None if self.pred0 is None
                else float(np.linalg.norm(np.asarray(meas)[:2] - self.pred0[:2]))}
        return np.asarray(meas, float)[:2], True, info


def smoothstep(x):
    x = min(max(x, 0.0), 1.0)
    return x * x * (3 - 2 * x)


class PerceptionAware:
    """(b) The guidance tag keeps predicting the landing tag through b; each new landing-tag observation
    is gated by its innovation against that prediction; after n_acc consecutive accepted observations
    the target is blended from the prediction to the landing-tag estimate over T_b (smoothstep).

    Gate: nu = z_L - x_pred (horizontal), S = (sig_p^2 + sig_m^2) I,
          sig_p = sigma0 + sigma_k * r_pred + |b| * sigma_yaw   (range-dependent + b-rotation term)
          sig_m = sigma0 + sigma_k * r_meas
          accept if |nu|^2 / S <= kappa^2
    n_rej consecutive rejections -> 'handoff_inconsistent' event; the target stays on the prediction.
    No blend start within t_max -> 'handoff_timeout' event and on_timeout ('accept_meas': blend anyway).
    Placeholder noise numbers until the Phase 3 detection model exists.
    """

    name = "perception_aware"

    def __init__(self, kappa=3.0, n_acc=3, n_rej=10, T_b=2.0, sigma0=0.03, sigma_k=0.01,
                 sigma_yaw_deg=2.0, t_max=10.0, on_timeout="accept_meas"):
        self.kappa, self.n_acc, self.n_rej, self.T_b = kappa, n_acc, n_rej, T_b
        self.sigma0, self.sigma_k = sigma0, sigma_k
        self.sigma_yaw = math.radians(sigma_yaw_deg)
        self.t_max, self.on_timeout = t_max, on_timeout
        self.pending_events = []

    def begin(self, t, pred, meas):
        self.t0 = t
        self.pred_last = None if pred is None else np.asarray(pred, float).copy()
        self.acc = self.rej = self.n_acc_total = self.n_rej_total = 0
        self.last_n = -1
        self.t_blend = None
        self.first_innov = None
        self.d_last = None
        self.inconsistent = False

    def _gate(self, z, pred, r_pred, r_meas, b_len):
        nu = np.asarray(z, float)[:2] - pred[:2]
        sp = self.sigma0 + self.sigma_k * (r_pred or 0.0) + b_len * self.sigma_yaw
        sm = self.sigma0 + self.sigma_k * (r_meas or 0.0)
        d = float(np.linalg.norm(nu) / math.sqrt(sp * sp + sm * sm))
        return d <= self.kappa, d, float(np.linalg.norm(nu))

    def step(self, t, pred, meas, *, meas_raw=None, meas_n=0, r_pred=None, r_meas=None, b_len=0.0):
        if pred is not None:
            self.pred_last = np.asarray(pred, float).copy()
        p = self.pred_last
        # gate each NEW landing-tag observation while not yet blending
        if self.t_blend is None and meas_raw is not None and meas_n != self.last_n:
            self.last_n = meas_n
            if p is None:                      # nothing to gate against: accept
                ok, d, nu = True, 0.0, None
            else:
                ok, d, nu = self._gate(meas_raw, p, r_pred, r_meas, b_len)
            self.d_last = d
            if self.first_innov is None:
                self.first_innov = nu
            if ok:
                self.acc += 1; self.n_acc_total += 1; self.rej = 0
            else:
                self.rej += 1; self.n_rej_total += 1; self.acc = 0
                if self.rej >= self.n_rej and not self.inconsistent:
                    self.inconsistent = True
                    self.pending_events.append({"event": "handoff_inconsistent", "n_rej": self.rej, "d": d})
            if self.acc >= self.n_acc:
                self.t_blend = t
                self.pending_events.append({"event": "blend_start", "after_s": t - self.t0, "d": d})
        if self.t_blend is None and t - self.t0 > self.t_max:
            self.pending_events.append({"event": "handoff_timeout", "action": self.on_timeout})
            if self.on_timeout == "accept_meas":
                self.t_blend = t
            else:
                self.t0 = t                    # keep holding on the prediction, re-arm the timer
        # target
        if self.t_blend is None or meas is None:
            xy = p[:2] if p is not None else (np.asarray(meas, float)[:2] if meas is not None else None)
            if xy is None:
                return np.zeros(2), False, {}
            return xy, False, {}
        w = smoothstep((t - self.t_blend) / self.T_b) if self.T_b > 0 else 1.0
        base = p if p is not None else np.asarray(meas, float)
        xy = (1 - w) * base[:2] + w * np.asarray(meas, float)[:2]
        done = w >= 1.0
        info = {}
        if done:
            info = {"innovation_m": self.first_innov, "n_accepted": self.n_acc_total,
                    "n_rejected": self.n_rej_total, "gate_d_last": self.d_last,
                    "inconsistent": self.inconsistent, "blend_s": self.T_b,
                    "gate_to_blend_s": self.t_blend - self.t0}
        return xy, done, info


def make(name: str, **kw):
    if name == "hard_switch":
        return HardSwitch(**kw)
    if name == "perception_aware":
        return PerceptionAware(**kw)
    raise ValueError(f"unknown handoff variant '{name}'")
