"""HiMAT controller core: state machine, tag tracks, landing-tag prediction (pure Python, no ROS).

All positions are in the local ENU frame (MAVROS "map"). The core never sees ground truth.
Heights: h = base_link z - tag-plane z. The down camera sits ~0.05 m below base_link, so at
h_land = 0.4 m the camera is ~0.35 m above the tag (full 0.169 m tag visible above ~0.29 m).

Drift handling (decision 2026-11-27, identical for every HiMAT variant):
  * ALIGN / DESCEND: the horizontal error and the height come directly from the latest landing-tag
    observation relative to the vehicle (p_rel_level = R_lb(t_img) p_body, i.e. attitude only), with
    a short latency correction, so EKF local-frame drift does not enter the error.
  * The local-frame tag tracks are constant-velocity Kalman filters (state: position + apparent
    velocity = EKF frame drift). They are used for prediction (via b), gating, bridging short
    dropouts, and as velocity feed-forward: ArduPilot tracks the commanded velocity in its EKF frame,
    which moves at the drift rate u, so a pure P loop would settle at e = u / kp (seen in M3, ~9 cm).

Approach speed (decision 2026-11-27, identical in every HiMAT variant): the speed limit falls smoothly
(smoothstep) from v_far at d >= d_far to v_near at d <= d_near, d = horizontal distance to the guidance-tag
estimate; the horizontal velocity command is slew-limited to a_max_xy (keeps the vehicle pitch, and so the
effective front-camera tilt, close to the mount tilt).

Landing-tag-lost fallback (decision 2026-11-27): hold briefly (t_hold_before_climb); if the tag does not
come back, BACKOFF: fly back along the tag line (guidance -> landing direction) to the point where the
guidance tag is inside the front view at h_app with margin, d_back = h_app / tan(tilt + vfov/2 - margin)
+ half the guidance edge + backoff_extra_m from the guidance-tag centre, while climbing to h_app; resume
APPROACH once the front camera has the guidance tag again (n_acq new front observations).

Baselines in the same core: use_guidance=False + a GPS waypoint (set_waypoint) = small-tag-only;
use_landing=False = large-tag-only (ALIGN/DESCEND on the guidance-tag prediction via b).

Usage: core = HimatCore(params, layout, handoff); core.start(t, pos, yaw); then every cycle
cmd = core.update(t, pos, observations). cmd.mode_request is "LAND" when ArduPilot LAND must be
engaged (h <= h_land, abort, ...). Events (transitions, handoff, LAND entry) go to core.events.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

STATES = ("SEARCH_GUIDANCE", "APPROACH", "HANDOFF", "ALIGN", "DESCEND", "TRACKED_DESCENT", "LOST_LANDING",
          "BACKOFF", "LOST_ALL", "LAND", "ABORT", "DONE")


@dataclass
class Params:
    h_app: float = 3.0            # approach height above the tag plane [m]
    v_app: float = 1.0            # max horizontal speed in SEARCH/APPROACH/ALIGN [m/s]
    kp_xy: float = 0.8            # horizontal P gain [1/s]
    kp_z: float = 0.8
    v_z_max: float = 0.5
    v_desc: float = 0.3           # descent speed in DESCEND [m/s]
    v_climb: float = 0.3          # climb speed when a tag is lost [m/s]
    e_align: float = 0.10         # horizontal error to start descent [m]
    t_align: float = 1.0          # time inside e_align before descent [s]
    e_hold: float = 0.25          # pause descent if horizontal error exceeds this [m]
    h_land: float = 0.8           # hand over to ArduPilot LAND below this height [m] (0.4 until 2026-11-29)
    h_commit: float = 0.6         # below this, a lost landing tag leads to LAND, never abort [m]
    n_acq: int = 3                # observations needed to acquire the guidance tag
    t_fresh: float = 0.5          # an observation older than this is "lost" [s]
    t_hold_before_climb: float = 2.0
    t_lost_landing_max: float = 15.0
    t_lost_all_max: float = 20.0
    t_search_max: float = 30.0
    v_search: float = 0.3         # SEARCH: slow advance along the surveyed approach heading [m/s]
    d_search_max: float = 4.0     # SEARCH: max advance distance [m] (0 = hover in place)
    t_global_max: float = 240.0
    ema_alpha: float = 0.3        # tag yaw smoothing only (positions use the CV Kalman track)
    cv_q_acc: float = 0.02        # CV track process noise (apparent acceleration) [m/s^2/sqrt(Hz)]
    cv_sigma0: float = 0.02       # CV track measurement noise floor [m] (placeholder)
    cv_sigma_k: float = 0.01      # ... plus this per metre of range (placeholder)
    cv_v0: float = 0.3            # initial velocity std [m/s]
    ff_enable: bool = True        # feed forward the track's apparent velocity
    ff_max: float = 0.3           # [m/s]
    b_frame: str = "tagframe"     # "tagframe" | "enu": which prediction drives APPROACH
    use_guidance: bool = True     # False -> small-tag-only baseline
    use_landing: bool = True      # False -> large-tag-only baseline
    handoff_cameras: tuple = ("down",)
    abort_mode: str = "LAND"
    # approach speed profile + acceleration limit (identical in all HiMAT variants)
    v_far: float = 1.75           # [m/s] at d >= d_far from the guidance tag
    v_near: float = 0.5           # [m/s] at d <= d_near
    d_far: float = 6.0
    d_near: float = 1.5
    a_max_xy: float = 0.5         # [m/s^2] slew limit on the horizontal velocity command
    # landing-tag-lost fallback
    backoff_margin_deg: float = 8.0
    backoff_extra_m: float = 0.3
    n_backoff_max: int = 3
    t_backoff_max: float = 25.0
    # large-tag-only: APPROACH -> ALIGN when the predicted landing point is this close
    e_handover_large: float = 0.3
    t_approach_stall: float = 6.0
    # large-tag-only (approved definition): in DESCEND the CV track (+ b) bridges when ID 0 leaves the views
    bridge_descend: bool = False
    t_bridge_max: float = 15.0  # over the predicted landing point this long without a landing tag -> BACKOFF
    # small-tag-only: GPS waypoint, then spiral search
    wp_arrive_tol: float = 0.3
    spiral_pitch_m: float = 0.6
    spiral_r_max: float = 2.0
    # tracked descent below h_land (pre-registered amendment 2026-11-29 20:31; OFF by default). Instead of handing
    # over to ArduPilot LAND at h_land, keep descending at td_v_desc (= LAND_SPEED) with a horizontal correction from
    # the landing-tag track (fresh: latest relative observation; blind: CV track incl. its drift velocity), capped at
    # td_v_xy_max. Height = min(EKF height, tag height at the last sighting - td_v_desc * time since). Hand over to
    # LAND at td_h_handover (base_link above GROUND) or td_t_blind_max after the last landing-tag sighting.
    tracked_descent: bool = False
    td_v_desc: float = 0.5            # [m/s] = ArduPilot LAND_SPEED 50 cm/s
    td_v_xy_max: float = 0.15         # [m/s] cap on the horizontal correction
    td_h_handover: float = 0.30       # [m] base_link above ground
    td_t_blind_max: float = 2.0       # [s] after the last landing-tag sighting
    td_tag_thickness: float = 0.008   # [m] tag plane above ground (printed tag on its plate)
    # touchdown guard (2026-11-29, Fahad): if the vehicle stops descending while the app still commands descent below
    # h_land (it touched the ground before the height rule fired), zero the horizontal command and request LAND at
    # once. Fires when the MEAN vertical speed over the last td_guard_t is below td_guard_vz (measured from the
    # vehicle height samples; the mean is robust to EKF height noise). Armed once td_guard_t of samples exist.
    td_guard_vz: float = 0.10         # [m/s]
    td_guard_t: float = 0.30          # [s]


@dataclass
class Command:
    vel: np.ndarray               # ENU velocity setpoint [m/s]
    yaw: float                    # ENU yaw [rad]
    target: np.ndarray            # [x, y, z_target]
    mode_request: str | None = None
    zero_first: bool = False      # send a zero-velocity setpoint before the mode request (tracked-descent exits)


class TagTrack:
    """Constant-velocity Kalman track of one tag in the local frame (per axis: position, velocity).
    The velocity is the APPARENT motion of a static tag, i.e. the EKF local-frame drift."""

    def __init__(self, alpha: float, q_acc=0.02, sigma0=0.02, sigma_k=0.01, v0=0.3):
        self.alpha, self.q, self.s0, self.sk, self.v0 = alpha, q_acc, sigma0, sigma_k, v0
        self.x = None              # (3, 2): [pos, vel] per axis
        self.Pc = None             # (3, 2, 2)
        self.yaw = None
        self.n = 0
        self.t_first = None
        self.t_last = None
        self.last_raw = None       # latest raw observation (local frame)
        self.last_range = None
        self.last_rel = None       # latest tag-minus-vehicle vector in level ENU axes
        self.last_veh = None       # vehicle local position at that image time (= raw - rel)

    def _predict(self, dt):
        F = np.array([[1.0, dt], [0.0, 1.0]])
        Q = self.q ** 2 * np.array([[dt ** 3 / 3, dt ** 2 / 2], [dt ** 2 / 2, dt]])
        self.x = self.x @ F.T
        self.Pc = F @ self.Pc @ F.T + Q

    def add(self, t, p, yaw, rng=None, p_rel=None):
        p = np.asarray(p, float)
        sig = self.s0 + self.sk * (rng or 0.0)
        if self.x is None:
            self.x = np.stack([p, np.zeros(3)], axis=1)
            self.Pc = np.tile(np.diag([sig ** 2, self.v0 ** 2]), (3, 1, 1))
            self.yaw, self.t_first = yaw, t
        else:
            dt = max(t - self.t_last, 0.0)
            if dt > 0:
                self._predict(dt)
            S = self.Pc[:, 0, 0] + sig ** 2                      # (3,)
            K = self.Pc[:, :, 0] / S[:, None]                    # (3, 2)
            innov = p - self.x[:, 0]
            self.x = self.x + K * innov[:, None]
            self.Pc = self.Pc - K[:, :, None] * self.Pc[:, 0, :][:, None, :]
            dy = math.atan2(math.sin(yaw - self.yaw), math.cos(yaw - self.yaw))
            self.yaw = self.yaw + self.alpha * dy
        self.n += 1
        self.t_last = t
        self.last_raw = p.copy()
        self.last_range = rng
        if p_rel is not None:
            self.last_rel = np.asarray(p_rel, float).copy()
            self.last_veh = p - self.last_rel

    @property
    def p(self):
        return None if self.x is None else self.x[:, 0].copy()

    def pos_at(self, t):
        if self.x is None:
            return None
        if t is None:
            return self.x[:, 0].copy()
        return self.x[:, 0] + self.x[:, 1] * max(t - self.t_last, 0.0)

    def vel(self):
        return np.zeros(3) if self.x is None else self.x[:, 1].copy()

    def age(self, t):
        return -1.0 if self.t_last is None else t - self.t_last

    def fresh(self, t, t_fresh):
        return self.t_last is not None and t - self.t_last <= t_fresh


def rot2(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


class HimatCore:
    def __init__(self, params: Params, layout: dict, handoff, variant: str = ""):
        self.P = params
        self.handoff = handoff
        self.variant = variant
        self.id_g = layout["guidance"]["id"]
        self.id_l = layout["landing"]["id"]
        self.b_tag = np.array(layout["b_tagframe_m"][:2], float)
        self.b_enu = np.array(layout["b_enu_m"][:2], float)
        self.rest_h = float(layout["vehicle_rest_height_m"])
        a = float(layout.get("approach_yaw_enu_rad", math.pi / 2))
        self.u_app = np.array([math.cos(a), math.sin(a)])   # surveyed approach direction (local ENU)
        tilt = float(layout.get("front_tilt_deg", 37.0))
        vfov = float(layout.get("front_vfov_deg", 53.13))
        a_near = float(layout.get("front_half_near_deg", vfov / 2))     # true near-edge half-angle (image bottom)
        g_edge = float(layout.get("guidance_black_edge_m", layout["guidance"].get("black_edge_m", 0.75)))
        ang = math.radians(tilt + a_near - params.backoff_margin_deg)
        self.d_back = (params.h_app / math.tan(ang) if ang < math.pi / 2 else 0.0) + g_edge / 2 + params.backoff_extra_m
        self.wp = None
        kw = dict(q_acc=params.cv_q_acc, sigma0=params.cv_sigma0, sigma_k=params.cv_sigma_k, v0=params.cv_v0)
        self.G = TagTrack(params.ema_alpha, **kw)
        self.L = TagTrack(params.ema_alpha, **kw)
        self.t_now = None
        self.state = None
        self.events: list[dict] = []
        self.status: dict = {}
        self.target = None
        self.last_pred = None
        self.z_tag_default = None
        self.n_g_front = 0
        self.t_g_front = None
        self.prev_vxy = np.zeros(2)
        self.t_prev = None
        self._kw = kw

    def set_waypoint(self, xy):
        """small-tag-only: GPS waypoint (surveyed landing tag) in the local frame."""
        self.wp = np.asarray(xy, float)[:2].copy()

    def v_profile(self, d):
        P = self.P
        x = (d - P.d_near) / max(P.d_far - P.d_near, 1e-6)
        x = min(max(x, 0.0), 1.0)
        return P.v_near + (P.v_far - P.v_near) * x * x * (3 - 2 * x)

    def _d_guid(self, pos):
        if self.G.p is None:
            return 1e9
        return float(np.linalg.norm(self.G.pos_at(self.t_now)[:2] - pos[:2]))

    def _bvec(self):
        return rot2(self.G.yaw) @ self.b_tag if self.P.b_frame == "tagframe" else self.b_enu

    # -------------------------------------------------------------- helpers
    def _event(self, t, kind, **kw):
        self.events.append({"t": t, "event": kind, "state": self.state, **kw})

    def _goto(self, t, new, **kw):
        if new != self.state:
            self._event(t, "transition", frm=self.state, to=new, **kw)
            self.state = new
            self.t_state = t

    def start(self, t, pos, yaw, z_ground=None):
        self.t0 = t
        self.yaw = yaw
        # tag plane assumed at take-off ground level until a tag is seen. z_ground = base_link z on the ground before
        # take-off (field app; on the real drone the EKF z is not ~0 on the ground). Without it (ROS node, SITL with z
        # ~0 on the ground): the previous rule, unchanged.
        if z_ground is not None:
            self.z_tag_default = float(z_ground) - self.rest_h
        else:
            self.z_tag_default = float(pos[2]) - self.rest_h if pos[2] < 1.0 else 0.0 - self.rest_h
        self.search_xy = np.asarray(pos[:2], float).copy()
        self.state = None
        self._goto(t, "SEARCH_GUIDANCE")
        self.align_since = None
        self.lost_since = None
        self.return_state = None
        self.n_backoff = 0
        self.stall_since = None
        self.arrived_t = None
        self.prev_vxy = np.zeros(2)
        self.t_prev = t

    def z_tag(self):
        t = self.t_now
        if self.L.p is not None:
            return float(self.L.pos_at(t)[2])
        if self.G.p is not None:
            return float(self.G.pos_at(t)[2])
        return self.z_tag_default

    def predictions(self):
        """Landing-tag position predicted from the guidance tag (both b frames)."""
        if self.G.p is None:
            return None, None
        pg = self.G.pos_at(self.t_now)
        p_tf = np.array([*(pg[:2] + rot2(self.G.yaw) @ self.b_tag), pg[2]])
        p_enu = np.array([*(pg[:2] + self.b_enu), pg[2]])
        return p_tf, p_enu

    def pred(self):
        p_tf, p_enu = self.predictions()
        return p_tf if self.P.b_frame == "tagframe" else p_enu

    def _ff(self, track):
        if not self.P.ff_enable or track is None or track.n < 3:
            return np.zeros(2)
        v = track.vel()[:2]
        n = np.linalg.norm(v)
        return v * (self.P.ff_max / n) if n > self.P.ff_max else v

    def _rel_landing(self, t, pos):
        """Tag minus vehicle (3,) from the latest landing observation relative to the vehicle (attitude
        only), corrected for the vehicle motion since the image (short local-frame difference); falls
        back to the CV track when the observation is stale."""
        L = self.L
        if L.fresh(t, self.P.t_fresh) and L.last_rel is not None:
            return L.last_rel + (L.last_veh - pos), True
        return L.pos_at(t) - pos, False

    def _rel_target(self, t, pos):
        """(target - vehicle (3,), fresh) for ALIGN/DESCEND: the landing tag, or for large-tag-only the
        guidance-tag observation + b (same relative, drift-free construction)."""
        if self.P.use_landing:
            return self._rel_landing(t, pos)
        G = self.G
        bv = np.array([*self._bvec(), 0.0])
        if G.fresh(t, self.P.t_fresh) and G.last_rel is not None:
            return G.last_rel + bv + (G.last_veh - pos), True
        return G.pos_at(t) + bv - pos, False

    def _target_track(self):
        return self.L if self.P.use_landing else self.G

    def _vel_to(self, pos, xy, z, vmax, vz_override=None, ff=None):
        e = np.asarray(xy) - pos[:2]
        v = self.P.kp_xy * e + (np.zeros(2) if ff is None else ff)
        n = np.linalg.norm(v)
        if n > vmax:
            v *= vmax / n
        if vz_override is None:
            vz = float(np.clip(self.P.kp_z * (z - pos[2]), -self.P.v_z_max, self.P.v_z_max))
        else:
            vz = vz_override
        self.target = np.array([xy[0], xy[1], z])
        return np.array([v[0], v[1], vz])

    # -------------------------------------------------------------- main step
    def ingest(self, obs):
        """obs: iterable of dicts {t, camera, tag_id, p_local (3,), yaw (rad)}."""
        for o in obs:
            if o["tag_id"] == self.id_g and self.P.use_guidance:
                self.G.add(o["t"], o["p_local"], o["yaw"], o.get("range"), o.get("p_rel"))
                if o["camera"] == "front":
                    self.n_g_front += 1
                    self.t_g_front = o["t"]
            elif o["tag_id"] == self.id_l and self.P.use_landing:
                if o["camera"] not in self.P.handoff_cameras:   # landing tag only from these cameras
                    continue
                if self.L.n == 0:
                    self._event(o["t"], "first_landing_obs", camera=o["camera"], range=o.get("range"))
                self.L.add(o["t"], o["p_local"], o["yaw"], o.get("range"), o.get("p_rel"))

    def update(self, t, pos, obs=()) -> Command:
        P = self.P
        pos = np.asarray(pos, float)
        self._td_exit_now = False
        self.ingest(obs)
        self.t_now = t
        zt = self.z_tag()
        h = pos[2] - zt
        z_app = zt + P.h_app
        g_fresh = self.G.fresh(t, P.t_fresh)
        l_fresh = self.L.fresh(t, P.t_fresh)
        req = None
        vel = np.zeros(3)
        vmax_prof = self.v_profile(self._d_guid(pos)) if self.G.p is not None else P.v_near

        if self.state not in ("LAND", "ABORT", "DONE") and t - self.t0 > P.t_global_max:
            self._goto(t, "ABORT", reason="global_timeout")
            req = P.abort_mode

        s = self.state
        if s == "SEARCH_GUIDANCE":
            if self.wp is not None:                                   # small-tag-only: GPS waypoint
                d = float(np.linalg.norm(self.wp - pos[:2]))
                if self.arrived_t is None and d < P.wp_arrive_tol:
                    self.arrived_t = t
                    self._event(t, "waypoint_arrived", d=d)
                if self.arrived_t is None:
                    vel = self._vel_to(pos, self.wp, z_app, self.v_profile(d + float(np.linalg.norm(self.b_tag))))
                else:                                                 # Archimedean spiral search
                    arc = P.v_search * (t - self.arrived_t)
                    r = math.sqrt(P.spiral_pitch_m * arc / math.pi)
                    th = 2 * math.pi * r / P.spiral_pitch_m
                    vel = self._vel_to(pos, self.wp + r * np.array([math.cos(th), math.sin(th)]), z_app, P.v_app)
                    if r > P.spiral_r_max:
                        self._goto(t, "ABORT", reason="spiral_search_exhausted")
                        req = P.abort_mode
                if req is None and self.L.n >= 1 and l_fresh:
                    self._begin_handoff(t, pos)
            else:
                adv = min(P.v_search * (t - self.t_state), P.d_search_max)
                vel = self._vel_to(pos, self.search_xy + adv * self.u_app, z_app, P.v_app)
                if self.L.n >= 1 and l_fresh:
                    self._begin_handoff(t, pos)
                elif self.G.n >= P.n_acq and g_fresh:
                    self._goto(t, "APPROACH")
                elif t - self.t_state > P.t_search_max:
                    self._goto(t, "ABORT", reason="search_timeout")
                    req = P.abort_mode

        elif s == "APPROACH":
            if self.L.n >= 1 and l_fresh:
                self._begin_handoff(t, pos)
                vel = self._handoff_step(t, pos, z_app)
            else:
                if g_fresh:
                    self.last_pred = self.pred()
                    self.lost_since = None
                elif self.G.age(t) > P.t_fresh and self.lost_since is None:
                    self.lost_since = t
                if not g_fresh and self.last_pred is not None and self.G.p is not None:
                    self.last_pred = self.pred()            # bridge with the CV track
                xy = self.last_pred[:2] if self.last_pred is not None else pos[:2]
                vel = self._vel_to(pos, xy, z_app, vmax_prof, ff=self._ff(self.G))
                near = (self.last_pred is not None and
                        float(np.linalg.norm(self.last_pred[:2] - pos[:2])) < P.e_handover_large)
                if P.use_landing and near:
                    self.stall_since = self.stall_since if self.stall_since is not None else t
                else:
                    self.stall_since = None
                if self.lost_since is not None and t - self.lost_since > P.t_hold_before_climb + 1.0:
                    self._enter_backoff(t, "guidance_lost_in_approach")
                elif self.stall_since is not None and t - self.stall_since > P.t_approach_stall:
                    self.stall_since = None
                    self._enter_backoff(t, "no_landing_tag_at_predicted_point")
                elif (not P.use_landing and g_fresh and self.last_pred is not None
                      and float(np.linalg.norm(self.last_pred[:2] - pos[:2])) < P.e_handover_large):
                    self._event(t, "large_only_align", err=float(np.linalg.norm(self.last_pred[:2] - pos[:2])))
                    self._goto(t, "ALIGN")

        elif s == "HANDOFF":
            vel = self._handoff_step(t, pos, z_app)

        elif s in ("ALIGN", "DESCEND"):
            e, fresh = self._rel_target(t, pos)
            tr = self._target_track()
            bridging = (P.bridge_descend and s == "DESCEND" and not fresh and tr.p is not None
                        and tr.age(t) <= P.t_bridge_max)
            if bridging and not getattr(self, "_bridge_logged", False):
                self._event(t, "descend_bridge_on_track", h=h)
                self._bridge_logged = True
            if not fresh and not bridging:
                if h <= P.h_commit and s == "DESCEND":
                    self._goto(t, "LAND", reason="target_tag_lost_below_h_commit", h=h)
                    req = "LAND"
                else:
                    self.return_state = s
                    self.lost_since = t
                    self._goto(t, "LOST_LANDING")
                    vel = self._vel_to(pos, pos[:2] + e[:2], pos[2], P.v_app, vz_override=0.0,
                                       ff=self._ff(self._target_track()))
            else:
                if fresh:
                    h = -float(e[2])                        # height above the target tag (relative)
                xy = pos[:2] + e[:2]
                err = float(np.linalg.norm(e[:2]))
                ff = self._ff(self._target_track())
                if s == "ALIGN":
                    vel = self._vel_to(pos, xy, pos[2] + (P.h_app - h), P.v_app, ff=ff)
                    if err < P.e_align:
                        self.align_since = self.align_since if self.align_since is not None else t
                        if t - self.align_since >= P.t_align:
                            self._goto(t, "DESCEND")
                    else:
                        self.align_since = None
                else:
                    vz = -P.v_desc if err < P.e_hold else 0.0
                    vel = self._vel_to(pos, xy, pos[2], P.v_app, vz_override=vz, ff=ff)
                    if h <= P.h_land:
                        if P.tracked_descent and P.use_landing:
                            self._enter_tracked_descent(t, pos, h, err)
                            vel, req = self._tracked_descent_step(t, pos, zt)     # same cycle: no DESCEND command
                        else:
                            self._goto(t, "LAND", reason="h_land", h=h, horiz_err_est=err)
                            req = "LAND"

        elif s == "TRACKED_DESCENT":
            vel, req = self._tracked_descent_step(t, pos, zt)

        elif s == "LOST_LANDING":
            tr = self._target_track()
            if tr.fresh(t, P.t_fresh):
                self._goto(t, self.return_state or "ALIGN", reason="target_reacquired")
                vel = np.zeros(3)
            elif t - self.lost_since > P.t_hold_before_climb:
                if P.use_guidance and self.G.p is not None:
                    self._enter_backoff(t, "landing_tag_lost")
                elif t - self.lost_since > P.t_lost_landing_max:
                    self._goto(t, "ABORT", reason="landing_lost_timeout")
                    req = P.abort_mode
                else:                                        # small-tag-only: climb over the last estimate
                    vel = self._vel_to(pos, tr.pos_at(t)[:2], pos[2], P.v_app,
                                       vz_override=P.v_climb if pos[2] < z_app else 0.0, ff=self._ff(tr))
            else:                                            # short hold for re-acquisition
                vel = self._vel_to(pos, tr.pos_at(t)[:2], pos[2], P.v_app, vz_override=0.0, ff=self._ff(tr))

        elif s == "BACKOFF":
            # fly back along the tag line until the front camera has the guidance tag again
            bv = self._bvec()
            bh = bv / max(float(np.linalg.norm(bv)), 1e-6)
            xy = self.G.pos_at(t)[:2] + bh * self.d_back
            vel = self._vel_to(pos, xy, z_app, P.v_near, ff=self._ff(self.G))
            front_fresh = self.t_g_front is not None and t - self.t_g_front <= P.t_fresh
            if self.n_g_front - self.g_front_at_backoff >= P.n_acq and front_fresh:
                self.last_pred = self.pred()
                self.lost_since = None
                self._goto(t, "APPROACH", reason="guidance_in_front_view",
                           d_from_backoff_point=float(np.linalg.norm(xy - pos[:2])))
            elif t - self.t_state > P.t_backoff_max:
                self._goto(t, "ABORT", reason="backoff_timeout")
                req = P.abort_mode

        elif s == "LOST_ALL":
            if self.L.n >= 1 and l_fresh:
                self._goto(t, "ALIGN", reason="landing_reacquired")
            elif g_fresh:
                self._goto(t, "APPROACH", reason="guidance_reacquired")
                self.lost_since = None
            elif t - self.lost_since > P.t_lost_all_max:
                self._goto(t, "ABORT", reason="all_lost_timeout")
                req = P.abort_mode
            else:
                vel = self._vel_to(pos, pos[:2], z_app, P.v_app)

        if self.state == "ABORT" and req is None and s != "ABORT":
            req = P.abort_mode

        # acceleration (slew) limit on the horizontal command
        dt = max(t - (self.t_prev if self.t_prev is not None else t), 0.0)
        if req is None and dt > 0:
            dv = vel[:2] - self.prev_vxy
            n = float(np.linalg.norm(dv))
            lim = P.a_max_xy * dt
            if n > lim:
                vel = vel.copy()
                vel[:2] = self.prev_vxy + dv * (lim / n)
        self.prev_vxy = vel[:2].copy()
        self.t_prev = t

        # status for logging
        p_tf, p_enu = self.predictions()
        tgt = self.target if self.target is not None else np.array([pos[0], pos[1], z_app])
        self.status = {
            "state": self.state, "pred_tagframe": p_tf, "pred_enu": p_enu,
            "landing_est": None if self.L.p is None else self.L.pos_at(t).copy(),
            "target": tgt, "h": h, "horiz_err_est": float(np.linalg.norm(tgt[:2] - pos[:2])),
            "guidance_age": self.G.age(t), "landing_age": self.L.age(t), "vel": vel}
        return Command(vel=vel, yaw=self.yaw, target=tgt, mode_request=req,
                       zero_first=bool(req) and self._td_exit_now)

    # -------------------------------------------------------------- tracked descent
    def td_height(self, t, pos, zt):
        """Conservative height of base_link above the tag plane in TRACKED_DESCENT: the LOWER of the EKF height
        (pos z - tag z in the local frame) and the tag height at the last sighting minus the commanded descent since.
        Returns (h_est, h_ekf, h_tag_est)."""
        P = self.P
        h_ekf = float(pos[2] - zt)
        L = self.L
        if L.last_rel is None:
            return h_ekf, h_ekf, None
        h_sight = float(-L.last_rel[2])                    # at the image time of the last sighting
        h_tag_est = h_sight - P.td_v_desc * max(t - L.t_last, 0.0)
        return min(h_ekf, h_tag_est), h_ekf, h_tag_est

    def _enter_tracked_descent(self, t, pos, h, err):
        self._td_z = []                                 # (t, z) height samples in TRACKED_DESCENT (touchdown guard)
        self._goto(t, "TRACKED_DESCENT", reason="h_land", h=h, horiz_err_est=err)
        self._event(t, "tracked_descent_start", h=h, horiz_err_est=err, landing_age=self.L.age(t))

    def td_guard_vz_mean(self, t):
        """Mean vertical speed over the last td_guard_t, or None until that much history exists."""
        z = getattr(self, "_td_z", [])
        if not z or t - z[0][0] < self.P.td_guard_t - 1e-9:
            return None
        t_old, z_old = next((tz for tz in reversed(z) if t - tz[0] >= self.P.td_guard_t - 1e-9), z[0])
        return (z[-1][1] - z_old) / max(z[-1][0] - t_old, 1e-6)

    def _tracked_descent_step(self, t, pos, zt):
        P = self.P
        if not hasattr(self, "_td_z"):
            self._td_z = []
        self._td_z.append((t, float(pos[2])))
        self._td_z = [tz for tz in self._td_z if t - tz[0] <= P.td_guard_t + 0.5]
        h_est, h_ekf, h_tag = self.td_height(t, pos, zt)
        blind = self.L.age(t)
        h_ground = h_est + P.td_tag_thickness
        vz_mean = self.td_guard_vz_mean(t)
        stalled = vz_mean is not None and abs(vz_mean) < P.td_guard_vz
        if stalled or h_ground <= P.td_h_handover or blind >= P.td_t_blind_max:
            reason = ("td_touchdown_guard" if stalled else
                      "td_height" if h_ground <= P.td_h_handover else "td_blind_timeout")
            self._goto(t, "LAND", reason=reason, h_est=h_est, h_ekf=h_ekf, h_tag_est=h_tag, landing_age=blind)
            self._event(t, "tracked_descent_end", reason=reason, h_est=h_est, h_ekf=h_ekf, h_tag_est=h_tag,
                        landing_age=blind, vz_mean_guard=vz_mean)
            self._td_exit_now = True
            return np.zeros(3), "LAND"
        e, fresh = self._rel_landing(t, pos)            # fresh: latest observation; blind: CV track (incl. drift)
        v = P.kp_xy * e[:2] + self._ff(self.L)
        n = float(np.linalg.norm(v))
        if n > P.td_v_xy_max:
            v *= P.td_v_xy_max / n
        self.target = np.array([pos[0] + e[0], pos[1] + e[1], zt])
        return np.array([v[0], v[1], -P.td_v_desc]), None

    def _enter_backoff(self, t, reason):
        self.n_backoff += 1
        if self.n_backoff > self.P.n_backoff_max:
            self._goto(t, "ABORT", reason="backoff_limit", n_backoff=self.n_backoff - 1)
            return
        self.g_front_at_backoff = self.n_g_front
        if self.P.use_landing and self.L.n > 0:      # restart the landing track for the next handoff
            self.L = TagTrack(self.P.ema_alpha, **self._kw)
            self._event(t, "landing_track_reset")
        self._goto(t, "BACKOFF", reason=reason, n_backoff=self.n_backoff, d_back_m=self.d_back)

    # -------------------------------------------------------------- handoff
    def _begin_handoff(self, t, pos):
        before = self.target.copy() if self.target is not None else None
        self._goto(t, "HANDOFF")
        self.handoff.begin(t, self.pred() if self.G.p is not None else None, self.L.pos_at(t).copy())
        self._handoff_before = before

    def _handoff_step(self, t, pos, z_app):
        pred = self.pred() if self.G.fresh(t, self.P.t_fresh) else None
        # last landing-tag estimate even if a frame was missed (avoids snapping back mid-blend);
        # a lasting loss is handled after HANDOFF by ALIGN -> LOST_LANDING
        meas = None
        if self.L.p is not None:
            e, _ = self._rel_landing(t, pos)
            meas = pos + e                                   # landing tag at the current vehicle frame
        xy, done, info = self.handoff.step(t, pred, meas, meas_raw=self.L.last_raw, meas_n=self.L.n,
                                           r_pred=self.G.last_range, r_meas=self.L.last_range,
                                           b_len=float(np.linalg.norm(self.b_tag)))
        for ev in getattr(self.handoff, "pending_events", []):
            self._event(t, ev.pop("event"), **ev)
        if hasattr(self.handoff, "pending_events"):
            self.handoff.pending_events = []
        ff = self._ff(self.L) if self.L.n >= 3 else self._ff(self.G)
        vmax = min(self.P.v_app, self.v_profile(self._d_guid(pos))) if self.G.p is not None else self.P.v_app
        vel = self._vel_to(pos, xy, z_app, vmax, ff=ff)
        if done:
            jump = None if self._handoff_before is None else float(
                np.linalg.norm(self.target[:2] - self._handoff_before[:2]))
            self._event(t, "handoff_done", setpoint_jump_m=jump, **info)
            self._goto(t, "ALIGN")
        return vel

    def on_disarmed(self, t):
        if self.state not in ("DONE",):
            self._goto(t, "DONE")
