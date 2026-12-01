# Batch D: reduced stress grid, HiMAT hard switch, certified nominal, G1, seeds 301-310, n = 10 per cell, n = 40 runs

Pre-registered 2026-11-28 (the project notes file: "stress grid at reduced size, only if time remains before 09:00"); all 4 cells ran, finished 00:18.
runs.csv = per-run rows for the 4 cells plus the reference (hard_switch seeds 301-310 of a_main_certified_G1), extracted from data/batches/*/batch.csv. No campaign_report sweep table: each cell is a single setting.

Cells (every cell keeps the other defaults: start offset radius 1.0 m, heading error +/-15 deg, tags yaw 0):
- tag yaw 45 / 90: both tags rotated in place by 45 / 90 deg relative to the approach heading (`tags.landing.yaw_deg`, `tags.guidance.yaw_deg`).
- heading error +/-45: uniform random start yaw error up to 45 deg (`spawn.yaw_max_deg=45`).
- start offset 2.5 m: uniform random start position offset radius 2.5 m (`spawn.offset_max_m=2.5`).

## Notes
- Label **ArduPilot-SITL**, G1 (sigma_h 0.45 m, tau 60 s), IMU noise on, render profile `campaign` with the down camera at 1456x1088, both cameras 15 Hz. Clean commit 2ed4aba (all 40).
- **Confound:** the reference cell is from commit 4ffc2de with the down camera at 1440x1080.
- **Not bit-reproducible:** the same seed can differ by a few cm between repeats. n = 10 per cell: rates have wide CIs (10/10 -> [0.692, 1.000], 9/10 -> [0.555, 0.997]).
- **Descent speeds:** HiMAT descends at v_desc 0.3 m/s to h_land 0.4 m, then LAND (PLND baselines use LAND_SPEED 0.5 m/s from 3 m / 6 m; not in this batch).
- **Success:** touchdown <= 0.10 m / <= 0.30 m from the landing-tag centre, touchdown detected; Clopper-Pearson 95 % CIs.

## Results (hard switch, n = 10 per cell)

| cell | <= 0.10 m | <= 0.30 m | td err median / p90 / max [m] | paired diff vs ref, median [m] (Wilcoxon p) | time to land median [s] |
|---|---|---|---|---|---|
| reference* | 10/10 | 10/10 | 0.040 / 0.077 / 0.098 | - | 24.8 |
| tag yaw 45 | 9/10 | 10/10 | 0.029 / 0.057 / 0.118 | -0.004 (0.49) | 24.7 |
| tag yaw 90 | 10/10 | 10/10 | 0.035 / 0.067 / 0.068 | +0.001 (0.70) | 24.8 |
| heading err +/-45 | 10/10 | 10/10 | 0.038 / 0.069 / 0.082 | -0.006 (0.70) | 25.2 |
| start offset 2.5 m | 9/10 | 10/10 | 0.039 / 0.067 / 0.124 | -0.004 (0.43) | 25.2 |

\* other commit and down resolution.

All 40 runs took the nominal state path (SEARCH_GUIDANCE, APPROACH, HANDOFF, ALIGN, DESCEND, LAND), with no back-offs, aborts or landing-tag losses; observed co-visibility median 1.0-1.27 s per cell. Realised spawn ranges: offset up to 2.18 m, heading error up to 44.8 deg.

## Findings
1. Within these ranges none of the four stresses changed the outcome detectably at n = 10: every run within 0.30 m, two runs at 0.118 m (tag yaw 45, seed 305) and 0.124 m (offset 2.5 m, seed 301) just outside 0.10 m, no paired difference vs the reference (all p > 0.4).
2. The detector and the tag-frame transforms handled in-plane tag rotation of 45 and 90 deg in these runs (ideal sim images).
3. This is a reduced grid (1 axis at a time, n = 10). It does not test combinations, G2 or lower detector rates together with these stresses.
