# Pre-registered test: tracked descent below h_land vs the 0.8 m blind LAND (2026-11-29; label ArduPilot-SITL)

Pre-registered in the project notes file ("Pre-registered amendment 2026-11-29 20:31 MST") before the code existed.
- Implementation: commit b821e0b.
- Analysis script and decision rule committed before the results: 792a2a0.
- Runs:
  - Field app (`--field-app`, 25 Hz pose and attitude), hard switch, field design (tilt 49 deg, h_app 4 m, R_start 7 m,
    calibrated cameras, measured lever arms, h_land 0.8 m).
  - Seeds 401-410, G1 and G2. Tracked descent (`HIMAT_TRACKED_DESCENT=1`) vs the current 0.8 m blind LAND.
  - n = 10 per cell, 40 runs, all from clean commit 792a2a0. Run between runs of the overnight campaign: it was paused
    20:34-21:40 and never ran two simulations at once.
- Produced by `analysis/tracked_descent_compare.py --data data/batches --out results/tracked_descent_test`
  (runs.csv, summary.json).

**Notes:**
- Not bit-reproducible: a few cm typically, up to ~6 cm same-seed.
- Descent: HiMAT v_desc 0.3 m/s to h_land 0.8 m.
  - Blind arm: then ArduPilot LAND at LAND_SPEED 0.5 m/s.
  - Tracked arm: then app-commanded 0.5 m/s with tag-track correction (<= 0.15 m/s), and LAND at 0.30 m above
    ground or 2.0 s after the last sighting.
- Success: touchdown detected and within 0.10 / 0.30 m of the landing-tag centre (ground truth). Clopper-Pearson 95 %
  CIs.
- n = 10 per cell: the CIs are wide.

## Results

| | G1 tracked | G1 blind 0.8 m | G2 tracked | G2 blind 0.8 m |
|---|---|---|---|---|
| completed / touchdown / LAND requested | 10 / 10 / 10 | 10 / 10 / 10 | 10 / 10 / 10 | 10 / 10 / 10 |
| <= 0.10 m [95 % CI] | **7/10** [0.35, 0.93] | 4/10 [0.12, 0.74] | **8/10** [0.44, 0.98] | 3/10 [0.07, 0.65] |
| <= 0.30 m [95 % CI] | 10/10 [0.69, 1.00] | 10/10 [0.69, 1.00] | 10/10 [0.69, 1.00] | 9/10 [0.56, 1.00] |
| touchdown err median / p90 / max [m] | **0.070** / 0.153 / 0.260 | 0.146 / 0.199 / 0.276 | **0.077** / 0.123 / 0.249 | 0.127 / 0.239 / 0.353 |
| LAND requested at (base_link above ground, median) | 0.29 m | 0.80 m | 0.30 m | 0.80 m |
| blind drift, LAND request -> touchdown (median) | **0.012 m** | 0.079 m | **0.012 m** | 0.101 m |
| motion from 0.8 m -> touchdown (median / p90)* | 0.069 / 0.090 m | 0.079 / 0.118 m | 0.081 / 0.123 m | 0.100 / 0.160 m |
| LAND request -> touchdown (median / max) | 0.26 / 0.52 s | 1.40 / 1.42 s | 0.28 / 0.52 s | 1.41 / 1.43 s |
| descent speed at touchdown (median / max) | 0.37 / 0.38 m/s | 0.35 / 0.38 m/s | 0.36 / 0.37 m/s | 0.36 / 0.38 m/s |
| bounce after touchdown (max) | 0.1 mm | 0.2 mm | 0.3 mm | 0.3 mm |
| tracked-descent exit reason | height 10/10, timer 0 | - | height 10/10, timer 0 | - |

\* For the tracked arm this includes the commanded correction towards the tag, not only drift.

Paired tracked - blind (same seed):
- G1: median -0.032 m, tracked better in 6/10, Wilcoxon p 0.28; <= 0.30 m discordant 0 / 0.
- G2: median -0.076 m, tracked better in 9/10, Wilcoxon **p 0.004**; <= 0.30 m discordant 1 / 0 (McNemar p 1.0).

State paths: 18/20 tracked runs and 18/20 blind runs were nominal.
- Seed 408 (G2) lost the landing tag in ALIGN in both arms.
- Seed 404 (G2, tracked only) lost it in DESCEND above h_land, before tracked descent starts. It backed off, re-did the
  approach, and landed 0.05 m from the tag.
- Neither is in the tracked-descent segment.

## Pre-registered decision rule
1. Within-0.30 m success not worse in either condition: **G1 10/10 vs 10/10, G2 10/10 vs 9/10. Passes.**
2. Median touchdown error improves: **G1 0.070 vs 0.146 m, G2 0.077 vs 0.127 m. Passes.**
3. No new safety problems: **passes.**
   - 20/20 tracked runs requested LAND and touched down.
   - LAND was requested at 0.29-0.30 m above ground by the height rule in every run; the 2 s timer never fired.
   - Touchdown came 0.26-0.52 s after the LAND request, so there was no late or missed LAND.
   - Descent speed at touchdown was 0.36-0.38 m/s, the same as the blind LAND (ArduPilot LAND below the hand-over in
     both arms).
   - No bounce (< 1 mm).
   - The horizontal command never exceeded 0.15 m/s (unit-tested limit).

**Recommendation per the rule: tracked descent for the field (`--tracked-descent`).** Fahad decides in the morning.

**Caveats:**
- n = 10 per cell.
- Ideal sim images.
- In SITL the barometer has no ground effect. The conservative height (the lower of EKF and the tag-based estimate) is
  unit-tested for +/- 0.15 m barometer error, but not exercised in SITL.
- On the real drone the 0.30 m hand-over is 8 cm above the 0.22 m rest height. The last 0.08 m are ArduPilot LAND.

## Next (pre-registered, conditional on this pass)
- Hard switch, perception-aware and small-only with tracked descent, G2 then G1, n = 30, seeds 301-330.
- Plan: scripts/campaigns/tracked_2026-11-30.yaml, launched after the overnight campaign.

## Added after the test: touchdown guard (Fahad's safety request, 2026-11-29 ~22:00; commit eb6fb67)
- **Rule:** while the app commands descent in TRACKED_DESCENT, if the mean vertical speed over the last 0.3 s is below
  0.10 m/s (the vehicle touched the ground before the height rule fired), it zeroes the command and requests LAND at
  once. The app and the ROS node send one zero-velocity setpoint before the LAND request on every tracked-descent exit.
- **Unit-tested:**
  - early ground contact at 0.55 m: LAND <= 0.35 s after contact, zero velocity;
  - no false trigger in normal, drifting and tag-lost descents;
  - a 0.2 s stall does not trigger it;
  - the zero setpoint is sent only on tracked-descent exits.
- **Known limitation, unit-tested:** an instantaneous +0.15 m EKF height jump cancels the measured descent and fires the
  guard early (LAND at ~0.6 m). That is the safe direction: the earlier blind-LAND behaviour from a lower height.
- **Offline check on the 20 tracked runs above (made without the guard), field_app/state.csv at 20 Hz:**
  - the lowest mean |vz| over any 0.3 s window in TRACKED_DESCENT was 0.30 m/s (threshold 0.10), so the guard would
    not have fired in any of them;
  - the results above therefore also describe the guarded version, which is what the follow-up batch runs.
