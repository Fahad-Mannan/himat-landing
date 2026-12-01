# Field design under measured-GPS conditions (batches FD_main_G1_core + FD_main_G1_rest): 6 methods, n = 30 each, n = 180 runs

Pre-registered 2026-11-29 (the project notes file, "Field design and Sunday-night batch"), reported as it came out. Campaign
scripts/campaigns/overnight_2026-11-29.yaml, clean commit 0f95adf for all 180 runs.
- Produced by `analysis/campaign_report.py --batch data/batches/FD_main_G1_core/batch.csv --batch
  data/batches/FD_main_G1_rest/batch.csv --out results/field_design_G1`. Extra outcomes from
  `analysis/a_g2_extra_stats.py` with the same two batches.
- Figures: results/figures_field_design/fig_FD_G1_*.
- **Skipped batches: none.** The pre-registered 08:00 cut rule did not fire. FD_main_G1_rest (large-only, PLND-A) ran in
  full, and the campaign finished at 01:34.
- Completion: 180/180 completed with touchdown detected.

## Design and notes
- Field design as in results/field_design_G2/README.md: tilt 49.0 deg, h_app 4.0 m, R_start 7.0 m, calibrated cameras,
  measured lever arms, **h_land 0.8 m for every method**, seeds 301-330 paired. Sim values: landing tag 0.169 m, front
  mount (0.20, 0, -0.075), decimate 1 (see FIELD_PARAMS.md "Sim vs field differences").
- Label **ArduPilot-SITL**. G1 = measured level: Gauss-Markov sigma_h 0.45 m/axis, tau 60 s. Survey error for PLND-A,
  PLND-A-high and small-only drawn from the same process. IMU noise on.
- **Not bit-reproducible:** a few cm typically, up to ~6 cm same-seed.
- **Descent speeds differ:**
  - PLND-A / PLND-A-high: ArduPilot LAND at 0.5 m/s from 3 m / 6 m.
  - HiMAT variants, small-only, large-only: v_desc 0.3 m/s to h_land 0.8 m, then LAND.
- **Success:** touchdown detected and within 0.10 / 0.30 m of the landing-tag centre (ground truth). Clopper-Pearson
  95 % CIs. Wilcoxon / exact McNemar: 15 pairs, no correction (Bonferroni threshold 0.0033).
- During this G1 part the campaign was paused between runs twice, for the pre-registered tracked-descent (20:34-21:40)
  and decimate (22:17-22:50) SITL checks. No simulations overlapped.

## Results (n = 30 per method)

| method | <= 0.10 m [95 % CI] | <= 0.30 m [95 % CI] | > 1.0 m | touchdown err median / p90 / max [m] | time to land median [s] |
|---|---|---|---|---|---|
| HiMAT hard switch | 18/30 [0.406, 0.773] | 30/30 [0.884, 1.000] | 0/30 | 0.076 / 0.147 / 0.188 | 23.3 |
| HiMAT perception-aware | 25/30 [0.653, 0.944] | 30/30 [0.884, 1.000] | 0/30 | 0.052 / 0.129 / 0.180 | 22.2 |
| small-only | 20/30 [0.472, 0.827] | 30/30 [0.884, 1.000] | 0/30 | 0.076 / 0.155 / 0.186 | 23.6 |
| large-only | 1/30 [0.001, 0.172] | 12/30 [0.227, 0.594] | 0/30 | 0.337 / 0.589 / 0.636 | 22.6 |
| PLND-A (3 m) | 22/30 [0.541, 0.877] | 24/30 [0.614, 0.923] | 4/30 | 0.062 / 1.150 / 1.995 | 18.1 |
| PLND-A-high (6 m) | **29/30** [0.828, 0.999] | 30/30 [0.884, 1.000] | 0/30 | 0.050 / 0.080 / 0.120 | 24.2 |

Selected paired comparisons (n = 30 pairs; full list in tables.md):

| a vs b | median diff a - b [m] | a better / b better | Wilcoxon p | <= 0.10 m a-only / b-only | McNemar p |
|---|---|---|---|---|---|
| hard switch vs PLND-A-high | +0.030 | 4 / 26 | < 1e-4 | 0 / 11 | **0.001** |
| perception-aware vs PLND-A-high | +0.005 | 10 / 20 | 0.11 | 1 / 5 | 0.22 |
| hard switch vs perception-aware | +0.030 | 5 / 25 | **0.0012** | 2 / 9 | 0.065 |
| hard switch vs small-only | +0.003 | 11 / 19 | 0.073 | 1 / 3 | 0.63 |

At <= 0.30 m and > 1 m, HiMAT, small-only and PLND-A-high do not differ: 30/30 within 0.30 m and no big miss for all four.

## Findings (flagged before interpretation)
1. **Under G1 the built-in PLND-A-high is at least as good as HiMAT, and better than the hard switch at 0.10 m**
   (29/30 vs 18/30, McNemar p 0.001). With 0.45 m GPS error the surveyed waypoint already puts the tag in the down view
   from 6 m. HiMAT's advantage is the G2 result (results/field_design_G2: no big misses vs 14/30 for PLND-A-high).
2. **Flag: the higher h_land costs HiMAT precision under G1 too.** Compared with batch a_main_certified_G1 (same seeds,
   h_land 0.4 m, earlier design):

   | method | <= 0.10 m, A -> FD | touchdown median, A -> FD [m] | LAND-entry error median, A -> FD [m] | blind LAND drift median / p90, A -> FD [m] | paired drift difference |
   |---|---|---|---|---|---|
   | hard switch | 28 -> 18 | 0.044 -> 0.076 | 0.035 -> 0.045 | 0.019 / 0.028 -> **0.070 / 0.115** | Wilcoxon p 3e-7 |
   | perception-aware | 29 -> 25 | 0.043 -> 0.052 | 0.034 -> 0.032 | 0.021 / 0.032 -> **0.050 / 0.101** | p 1e-6 |
   | small-only | 29 -> 20 | 0.036 -> 0.076 | 0.026 -> 0.037 | 0.017 / 0.029 -> **0.056 / 0.118** | p 1e-7 |

   - As at G2, the error at LAND entry is about the same and the blind LAND segment from 0.8 m drifts about 3x more.
   - PLND-A / PLND-A-high (no h_land) are unchanged at 0.10 m (22 -> 22, 29 -> 29). Their "drift" column also rises, but
     only because the metric now starts at 0.8 m instead of 0.4 m; PLND keeps correcting during LAND.
   - Tracked descent (pre-registered test, results/tracked_descent_test) removes most of this drift. The follow-up
     batch with tracked descent (same seeds) gives the matching numbers.
3. Perception-aware is better than hard switch under G1 (Wilcoxon p 0.0012, below the 15-test Bonferroni threshold
   0.0033; 25 vs 18 within 0.10 m, McNemar p 0.065). Under G2 the difference was not significant (p 0.07 / 1.0). This
   is the first significant C2 result; worth re-checking with tracked descent before the paper says more than "minor".
4. Large-only fails at 0.10 m as before (1/30); the CV track cannot bridge the blind descent.
