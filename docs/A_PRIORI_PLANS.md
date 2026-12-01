# Analysis plans specified in advance

Bracketed text marks editorial replacements of internal names; all other text is verbatim.

The paper (Sec. V.J) states that batches were specified in advance in dated project commits. The records lived in the
project notes file of the private development repository. Each section below is copied verbatim from that file as it
stood at the cited commit, before the corresponding runs. Later result lines are not included. The only edits are
redactions: home-directory paths, network addresses and user names.

| commit (development history) | commit date | section |
|---|---|---|
| 5ca53e2 | 2026-11-28 11:41 -0700 | Paper framing and Saturday-night batch |
| 0f95adf | 2026-11-29 14:06 -0700 | Field design and Sunday-night batch |
| 29f9b3a | 2026-11-29 20:31 -0700 | Pre-registered amendment 2026-11-29 20:31 |
| dccd387 | 2026-11-29 22:14 -0700 | Pre-registered plan 2026-11-29 22:14 |
| 659ffe5 | 2026-11-29 23:41 -0700 | Pre-registered plan 2026-11-29 23:41 |

---
### From commit 5ca53e2 (2026-11-28 11:41 -0700)

#### Paper framing and Saturday-night batch (decision 2026-11-28, pre-registered before results)
- C1 = the size-aware certificate predicts co-visibility (validated by the tilt sweep, results/tilt_sweep_certified_G1).
  Landing success also depends on how long gaps can be bridged; the detection-rate batch quantifies it.
- C2 (perception-aware handoff) is demoted to a minor result unless the batch shows otherwise.
- C3 = the degraded-GPS comparison.
- Batch, in priority order, reported whatever it shows:
  - A: all 6 methods, certified nominal, G2, seeds 301-330. Surveys draw from the same G2 process (sigma 1.5 m,
    no glitches).
  - B: hard_switch on the certified and naive designs at 10 and 5 Hz (both cameras), G1, 20 seeds each. Add the
    Pi bench rate if it is measured before launch.
  - C: GPS-free, hard_switch + perception_aware, certified, 20 seeds.
  - D: stress grid at reduced size, only if time remains before 09:00.
- Down camera 1456x1088. If the front calibration shows 960x600 is a crop: STOP before launching and redesign.
- Board: Fahad may use an OpenCV 5.0 board with the same spec (non-legacy); the measured square size will follow.
- GPS-free mode (M6) is NOT implemented yet (2026-11-28 midday).
  - Proposed: GPS until the guidance tag is acquired; then the tag map is frozen in the current local frame,
    vision_pose is fed to EKF3 (VISO_TYPE 1, EK3_SRC2_POSXY 6, yaw from compass), the source set is switched
    (MAV_CMD_SET_EKF_SOURCE_SET), and SITL GPS is disabled by the sim tools.
  - Needs building + pilots before C can run.

---
### From commit 0f95adf (2026-11-29 14:06 -0700)

#### Field design and Sunday-night batch (decision 2026-11-29, pre-registered before results)
- Measured (Fahad 2026-11-29, label bench): front camera base_link FLU (0.20, 0, -0.075) m, tilt 49.0 deg (phone
  inclinometer, drone level); down camera (-0.02, +0.02, -0.17) m, straight down, image right = nose (to verify with a
  photo); base_link 0.22 m above ground when landed (sim airframe stays 0.195 m; field layout uses 0.22).
- Sim nominal = field design: tilt 49.0, h_app 4.0, R_start 7.0 m to ID 0 (start_distance_m 6.35), calibrated cameras,
  measured lever arms. Certificate (results/certified_field_design): m_full +0.468 m, +0.239 m at mount - 3, theta_max
  slack 2.19 deg; feasible mount 48.55-51.15 deg at R 7 m (49.0 is 0.45 deg above the lower bound; centre 49.85).
  47.5 deg / R 8 m no longer passes with the measured lever arms.
- h_land = 0.8 m for every method (was 0.4): full landing tag in the down view for 95 % of DESCEND samples at G1
  (analysis/h_land_budget.py: per-axis error + lever arm + 5 deg tag yaw + attitude, true short-axis half-angle 16.3 deg;
  G1 needs 0.761 m, G2 0.923 m; at 0.80 m the full tag is in view for 97.6 % (G1) / 86.9 % (G2) of samples).
  err_at_h_land_m now uses the config h_land (0.8): not comparable with earlier batches (0.4).
- PLND_CAM_POS = FRD (-0.02, -0.02, +0.17) (himat_plnd.parm).
- Field world folder for the Pi: field/pad/field_design (heading placeholder; field/tools/set_heading.py).
- Sunday-night batch (scripts/campaigns/overnight_2026-11-29.yaml): field design, all 6 methods, G2 then G1, seeds
  301-330. Cut rule: if the ETA passes 08:00, G1 is cut to hard switch, perception-aware, PLND-A-high, small-only
  (G1_rest = large-only + PLND-A is optional and skipped automatically by the deadline rule).

---
### From commit 29f9b3a (2026-11-29 20:31 -0700)

#### Pre-registered amendment 2026-11-29 20:31 MST: tracked descent below h_land (Fahad's decision, option a)
Written before any tracked-descent code exists or any run with it.
- Problem (results/field_design_G2): the blind ArduPilot LAND from h_land 0.8 m drifts 9-15 cm median at G2
  (3-3.5 cm from 0.4 m in batch A); the error at LAND entry is unchanged (5-6 cm).
- Design (shared controller core, flag `tracked_descent`, OFF by default; field app `--tracked-descent`; ROS
  configs *_tracked.yaml). Below h_land the app keeps commanding:
  - vertical: descent at LAND_SPEED (0.5 m/s);
  - horizontal: correction from the tag track's drift estimate (constant-velocity track; apparent tag velocity = EKF
    frame drift), capped at 0.15 m/s.
  - Height after the last tag sighting: the tag-measured height at the last sighting minus the commanded descent
    since then; use the more conservative (LOWER) of that and the EKF height (barometer not trusted alone near the
    ground).
  - Hand over to ArduPilot LAND when the estimated base_link height is 0.30 m, or 2.0 s after the last tag sighting,
    whichever comes first.
  - Override logic unchanged: any mode change the app did not request latches OVERRIDE.
  - All limits unit-tested.
- Test (field app, field design, paired seeds 401-410, G1 and G2): tracked descent vs the current 0.8 m blind LAND,
  40 runs. One simulation at a time: after the batch, or between batch runs as before.
  - Report: within 0.10 m and 0.30 m, median and p90 error, blind-segment drift, and touchdown problems (bounces, hard
    landings, late or missed LAND).
- Decision rule: recommend tracked descent for the field only if (1) within-0.30 m success is not worse in either G1
  or G2, (2) median touchdown error improves, and (3) no new safety problems appear. Otherwise recommend keeping the
  0.8 m blind LAND. Fahad decides in the morning which one is flown.
- If it passes: queue hard switch, perception-aware and small-only with tracked descent, G1 and G2, n = 30, seeds
  301-330 (same as FD_main), after the current batch. It may run on into the morning.

---
### From commit dccd387 (2026-11-29 22:14 -0700)

#### Pre-registered plan 2026-11-29 22:14 MST: detector decimate 2 for the field (Pi 4 bench, Fahad)
- Bench (label bench, Pi 4 on 3S + converter, data on the Pi in ~/himat/data/bench/20261129_150631_* and _151358_*):
  power test passed (3 min, front detector 4 threads + down stream <user>@<host>; get_throttled 0x0, 41 C).
  Front 960x600, decimate 1, 4 threads: 8.13 Hz processed of 48 fps, detect p50/p95 125/143 ms, sensor->result p50
  153 ms. Decimate 2, 2 threads: 40.05 Hz of 55 fps, detect 24.8/26.6 ms, sensor->result 44.9/53.6 ms.
- Field defaults proposed by Fahad: decimate 2, 2 threads per camera, refine_edges on, detector rate capped at 15 Hz
  per camera (= sim campaign profile).
- SITL test (before results): field app, tracked descent, hard switch, field design, G1, paired seeds 401-410,
  decimate 2 vs decimate 1, 20 runs, one simulation at a time (between batch runs, as before). Report median / p90
  touchdown error, <= 0.10 / 0.30 m, detection range (camera->tag range at the first detection of each tag) and
  decision margins (median, p5) per tag and camera. Caveat to state: sim images are ideal (no blur/noise), so
  decimation costs less range in SITL than on the real cameras; the bench range test on the Pi is the real check.

---
### From commit 659ffe5 (2026-11-29 23:41 -0700)

#### Pre-registered plan 2026-11-29 23:41 MST: SITL check of the field detection latency
- Field latencies (Pi 4 bench, decimate 2, 15 Hz cap): sensor -> result p50 front 73-74 ms, down 114-128 ms; SITL
  apriltag_ros ~25 ms. Expectation (by construction: image-time pose lookup, motion-since-image correction, timers on
  image time): no material effect.
- Test (before results): field app, tracked descent, hard switch, field design, G1, paired seeds 401-410; total
  camera -> app latency held at >= 75 ms (front) / 120 ms (down) by a delay line in the app's camera workers (results
  released at image time + target; detector rate unchanged) vs no added delay. 20 runs, one simulation at a time,
  right AFTER the overnight batch and BEFORE the tracked-descent follow-up batch.
- Report the same metrics as the decimate test (median / p90 touchdown error, <= 0.10 / 0.30 m, first-detection range
  per tag and camera, decision margins, state paths) plus the measured image -> app latency per camera.
- If it shows a problem: report to Fahad before changing anything.

