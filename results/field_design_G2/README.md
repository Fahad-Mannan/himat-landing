# Field design under degraded GPS (batch FD_main_G2): 6 methods, n = 30 each, n = 180 runs

Pre-registered 2026-11-29 (the project notes file, "Field design and Sunday-night batch"), reported as it came out. Campaign
scripts/campaigns/overnight_2026-11-29.yaml, started 14:15 from clean commit 0f95adf.
- Produced by `analysis/campaign_report.py --batch data/batches/FD_main_G2/batch.csv --out results/field_design_G2`
  (tables.md, summary.csv, paired.csv).
- Extra outcomes from `analysis/a_g2_extra_stats.py --batch data/batches/FD_main_G2/batch.csv --out
  results/field_design_G2` (extra_stats.*).
- Figures: results/figures_field_design/fig_FD_G2_*.
- Completion: 180/180 completed with touchdown detected, all from clean commit 0f95adf (`git_dirty` False).

## Design and notes
- **Field design:**
  - Front camera: mount tilt 49.0 deg, measured lever arm (0.20, 0, -0.075) m.
  - Down camera: measured lever arm (-0.02, 0.02, -0.17) m.
  - Approach: h_app 4.0 m, start 7.0 m from the guidance tag (6.35 m from the landing tag).
  - Cameras: calibrated (bench), rendered as an equivalent pinhole with the true edge angles; detection 15 Hz.
  - Landing: **h_land 0.8 m for every method** (was 0.4 m).
  - PLND_CAM_POS is the measured lever arm.
  - Seeds 301-330, paired across methods.
- Label **ArduPilot-SITL**. G2: stress test, not measured. Gauss-Markov sigma_h 1.5 m/axis, tau 30 s, plus 3 m step
  glitches of 10 s about every 120 s. Survey error (PLND-A, PLND-A-high, small-only) from the same process without
  glitches. IMU noise on.
- **Not bit-reproducible:** a same-seed repeat differs by a few cm typically, up to ~6 cm observed. Paired comparisons
  use one run per (method, seed).
- **Descent speeds differ:**
  - PLND-A / PLND-A-high descend in ArduPilot LAND at LAND_SPEED 0.5 m/s from 3 m / 6 m.
  - HiMAT variants and small-/large-only descend at v_desc 0.3 m/s to h_land 0.8 m, then LAND at 0.5 m/s.
- **Success:** touchdown detected and within 0.10 m (primary) / 0.30 m (secondary) of the landing-tag centre (ground
  truth). Clopper-Pearson 95 % CIs. Wilcoxon signed-rank and exact McNemar, no multiplicity correction, information only.
- The batch was paused once, 16:04-16:40, between two runs, for a separate SITL check. No simulations overlapped, and
  run results are unaffected (wall_s of the run around the pause is inflated).
- `err_at_h_land_m` is now measured at 0.8 m. It is not comparable with batch A (0.4 m); use `land_entry_err_m` and
  `drift_h_land_to_touchdown_m` for comparisons.

## Results (n = 30 per method)

| method | <= 0.10 m [95 % CI] | <= 0.30 m [95 % CI] | > 1.0 m | touchdown err median / p90 / max [m] | time to land median [s] |
|---|---|---|---|---|---|
| HiMAT hard switch | 9/30 [0.147, 0.494] | **30/30** [0.884, 1.000] | 0/30 | 0.144 / 0.226 / 0.265 | 24.9 |
| HiMAT perception-aware | 8/30 [0.123, 0.459] | 28/30 [0.779, 0.992] | 0/30 | 0.163 / 0.293 / 0.740 | 23.0 |
| small-only | 7/30 [0.099, 0.423] | 25/30 [0.653, 0.944] | 2/30 | 0.179 / 0.350 / 4.902 | 34.3 |
| large-only | 1/30 [0.001, 0.172] | 10/30 [0.173, 0.528] | 6/30 | 0.381 / 1.341 / 1.954 | 25.0 |
| PLND-A (3 m) | 3/30 [0.021, 0.265] | 5/30 [0.056, 0.347] | 25/30 | 2.417 / 3.588 / 4.314 | 13.5 |
| PLND-A-high (6 m) | 13/30 [0.255, 0.626] | 16/30 [0.343, 0.717] | 14/30 | 0.164 / 3.504 / 4.044 | 23.4 |

Paired comparisons (n = 30 pairs; full list in tables.md and extra_stats.md):

| comparison | <= 0.30 m: a-only / b-only, McNemar p | > 1.0 m: a-only / b-only, McNemar p | touchdown err median diff (Wilcoxon p) |
|---|---|---|---|
| hard switch vs PLND-A-high | 14 / 0, **p 0.0001** | 0 / 14, **p 0.0001** | -0.048 m (p 0.026) |
| perception-aware vs PLND-A-high | 13 / 1, **p 0.0018** | 0 / 14, **p 0.0001** | -0.041 m (p 0.033) |
| hard switch vs small-only | 5 / 0, p 0.063 | 0 / 2, p 0.5 | -0.038 m (p 0.028) |
| perception-aware vs small-only | 4 / 1, p 0.375 | 0 / 2, p 0.5 | -0.024 m (p 0.42) |

At <= 0.10 m, PLND-A-high is ahead of both HiMAT variants in this batch (13 vs 9 and 8), but not significantly
(McNemar p 0.48 and 0.27).

## Findings (flagged before interpretation)
1. **The degraded-GPS result (C3) holds at <= 0.30 m and > 1 m.**
   - HiMAT hard switch: 30/30 within 0.30 m and no miss above 1 m.
   - PLND-A-high: 16/30 and 14/30.
   - All four p <= 0.002, below the Bonferroni threshold 0.006.
2. **Flag: precision at 0.10 m dropped, and the cause is the higher h_land (blind LAND from 0.8 m).** Compared with
   batch A (results/main_certified_G2: same seeds and G2 process, h_land 0.4 m):

   | method | <= 0.10 m, A -> FD | touchdown median, A -> FD [m] | error at LAND entry median, A -> FD [m] | LAND-segment drift median / p90, A -> FD [m] | paired drift difference |
   |---|---|---|---|---|---|
   | hard switch | 20 -> 9 | 0.075 -> 0.144 | 0.058 -> 0.049 | 0.035 / 0.067 -> **0.092 / 0.173** | Wilcoxon p 7e-5 |
   | perception-aware | 22 -> 8 | 0.063 -> 0.163 | 0.056 -> 0.059 | 0.030 / 0.043 -> **0.118 / 0.235** | p < 1e-4 |
   | small-only | 18 -> 7 | 0.081 -> 0.179 | 0.072 -> 0.059 | 0.035 / 0.075 -> **0.146 / 0.212** | p < 1e-4 |

   - The controlled part of the landing is as good as before: error at LAND entry 5-6 cm.
   - The extra error is all in the blind segment, which is now twice as tall (median LAND entry at 0.80 m), with the
     G2 GPS error moving the EKF frame that ArduPilot LAND holds.
   - The design also changed between A and FD (tilt, start distance, lever arms, calibrated cameras). Those affect the
     approach and handover, not the blind segment, and the LAND-entry error did not change.
   - The same pattern appears at G1 in the field-app 25/50 Hz check (results/field_app_sitl/rate_25_vs_50) and in
     FD_main_G1 (results/field_design_G1).
3. PLND-A and PLND-A-high (no h_land) are essentially unchanged from batch A: 3/30 vs 5/30, and 13/30 vs 15/30, within
   0.10 m. Their failures are again the survey/GPS error putting the tag outside the down view.
4. Perception-aware vs hard switch: no significant difference (Wilcoxon p 0.07, McNemar p 1.0). C2 stays minor.
