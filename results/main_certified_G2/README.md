# Main certified campaign under degraded GPS (batch A_main_certified_G2): 6 methods, n = 30 each, n = 180 runs

Pre-registered 2026-11-28 (the project notes file, "Paper framing and Saturday-night batch"), reported as it came out.
Design: certified nominal (mount tilt 47.5 deg, h_app 4.0 m, start 8.0 m from the guidance tag, one-pad layout L_par -0.65 m), seeds 301-330, all methods paired on seed.
Produced by `analysis/campaign_report.py --batch data/batches/A_main_certified_G2/batch.csv --out results/main_certified_G2` (tables.md, summary.csv, paired.csv).
Completion: 180/180 runs completed, 180/180 touchdowns detected; 2 aborts (small-only), 3 runs with a back-off.

## Notes (apply to every table here)
- Label **ArduPilot-SITL** (Copter-4.6.3 SITL + Gazebo Harmonic), GPS level **G2** (stress test, not measured: Gauss-Markov sigma_h 1.5 m/axis, tau 30 s, plus 3 m step glitches of 10 s about every 120 s). Injected horizontal GPS error RMS per run: median 2.0-2.2 m per method. Survey error for PLND-A / PLND-A-high / small-only drawn from the same G2 process without glitches (median 1.84 m, same draw per seed for all three).
- IMU noise on; render profile `campaign` with the down camera at **1456x1088** (real B0445) and front 960x600, both 15 Hz (detector rate placeholder; measured down rate 15.0 Hz, processed_frac 1.0 in every run). The G1 main campaign (results/main_certified_G1) used 1440x1080 at commit 4ffc2de, so G1 vs G2 differs in commit and down resolution as well as GPS level.
- All runs from clean commit 2ed4aba (`git_dirty` False for all 180).
- **Not bit-reproducible:** the same seed can differ by a few cm between repeats (timing-dependent scheduling of SITL, Gazebo and ROS). Paired comparisons use one run per (method, seed).
- **Descent speeds differ:** PLND-A / PLND-A-high descend in ArduPilot LAND at LAND_SPEED 0.5 m/s from 3 m / 6 m; HiMAT variants and small-/large-only approach at 4 m and descend at v_desc 0.3 m/s to h_land 0.4 m, then LAND.
- **Success:** primary touchdown <= 0.10 m from the landing-tag centre (ground truth), secondary <= 0.30 m, plus touchdown detected. An abort counts as a failure (the vehicle lands where it is). Clopper-Pearson 95 % CIs. Paired tests: Wilcoxon signed-rank (touchdown error), exact McNemar (success <= 0.10 m); 15 comparisons, no multiplicity correction, information only.
- Sim images are ideal (no blur/noise); detection ranges are optimistic.

## Results (n = 30 per method)

| method | success <= 0.10 m [95 % CI] | <= 0.30 m [95 % CI] | touchdown err median / p90 / max [m] | time to land median [s] |
|---|---|---|---|---|
| HiMAT hard switch | 20/30 [0.472, 0.827] | 28/30 [0.779, 0.992] | 0.075 / 0.199 / 0.438 | 25.7 |
| HiMAT perception-aware | 22/30 [0.541, 0.877] | 30/30 [0.884, 1.000] | 0.063 / 0.139 / 0.230 | 24.1 |
| small-only | 18/30 [0.406, 0.773] | 28/30 [0.779, 0.992] | 0.081 / 0.221 / 5.480 | 33.9 |
| large-only | 2/30 [0.008, 0.221] | 9/30 [0.147, 0.494] | 0.463 / 1.568 / 2.018 | 27.0 |
| PLND-A (3 m) | 5/30 [0.056, 0.347] | 5/30 [0.056, 0.347] | 2.430 / 3.531 / 4.200 | 14.4 |
| PLND-A-high (6 m) | 15/30 [0.313, 0.687] | 16/30 [0.343, 0.717] | 0.103 / 3.723 / 4.087 | 24.0 |

Time to land is from the start of the core mission (CORE phase).

Selected paired comparisons (a - b, n = 30 pairs; full list in tables.md):

| a vs b | median td-err diff [m] | a better / b better seeds | Wilcoxon p | succ10 a-only / b-only | McNemar p |
|---|---|---|---|---|---|
| hard switch vs PLND-A-high | -0.035 | 18 / 12 | 0.015 | 10 / 5 | 0.30 |
| perception-aware vs PLND-A-high | -0.042 | 19 / 11 | 0.008 | 11 / 4 | 0.12 |
| hard switch vs PLND-A | -2.371 | 27 / 3 | < 0.001 | 17 / 2 | < 0.001 |
| hard switch vs small-only | -0.007 | 18 / 12 | 0.43 | 6 / 4 | 0.75 |
| perception-aware vs small-only | -0.023 | 20 / 10 | 0.025 | 7 / 3 | 0.34 |
| hard switch vs perception-aware | +0.009 | 10 / 20 | 0.043 | 2 / 4 | 0.69 |

## Added 2026-11-29: <= 0.30 m and big-miss (> 1.0 m) comparisons (no new runs)
Produced by `analysis/a_g2_extra_stats.py --batch data/batches/A_main_certified_G2/batch.csv --out results/main_certified_G2` (extra_stats.md, extra_stats_rates.csv, extra_stats_paired.csv). n = 30 per method, paired on seed; Clopper-Pearson 95 % CIs; exact McNemar (two-sided binomial on discordant pairs). 8 tests, no correction applied; the Bonferroni threshold would be 0.05/8 = 0.006.

| method | success <= 0.30 m [95 % CI] | big miss > 1.0 m [95 % CI] |
|---|---|---|
| HiMAT hard switch | 28/30 [0.779, 0.992] | 0/30 [0.000, 0.116] |
| HiMAT perception-aware | 30/30 [0.884, 1.000] | 0/30 [0.000, 0.116] |
| small-only | 28/30 [0.779, 0.992] | 2/30 [0.008, 0.221] |
| PLND-A-high (6 m) | 16/30 [0.343, 0.717] | 14/30 [0.283, 0.657] |

| comparison (n = 30 pairs) | <= 0.30 m: a-only / b-only, McNemar p | > 1.0 m: a-only / b-only, McNemar p |
|---|---|---|
| hard switch vs PLND-A-high | 12 / 0, p 0.0005 | 0 / 14, p 0.0001 |
| perception-aware vs PLND-A-high | 14 / 0, p 0.0001 | 0 / 14, p 0.0001 |
| hard switch vs small-only | 2 / 2, p 1.0 | 0 / 2, p 0.5 |
| perception-aware vs small-only | 2 / 0, p 0.5 | 0 / 2, p 0.5 |

Reading: against PLND-A-high both HiMAT variants differ significantly at <= 0.30 m and in big misses (all four p <= 0.0005, below the Bonferroni threshold): no HiMAT run missed by more than 1 m, PLND-A-high did in 14/30. Against small-only the differences are not significant (small-only's 2 big misses are its 2 SEARCH aborts). Figure: results/figures_overnight_2026-11-28/fig_A_G2_outcomes.*

## Findings (flagged before interpretation)
1. **The built-in PLND baselines fail by GPS/survey error, as expected under G2.** PLND-A-high is bimodal: 16 runs land within 0.11 m (15 within 0.10 m), 14 land 1.6-4.1 m away. Every failure had at most 112 down-camera landing-tag detections during the whole run (5 had none); every success had 415 or more. The tag was outside or at the edge of the down footprint at the surveyed waypoint and PLND did not pull it in. PLND-A (3 m, smaller footprint) succeeds in 5/30.
2. **HiMAT keeps its >= 0.30 m rate under G2 (28/30 and 30/30) where the PLND baselines do not (5/30, 16/30)**, and beats PLND-A-high on touchdown error (Wilcoxon p 0.015 / 0.008). The 0.10 m rate difference vs PLND-A-high is not significant at n = 30 (McNemar p 0.30 / 0.12). This is the C3 comparison: the 0.10 m success rate under G2 is lower for HiMAT too (20-22/30 vs 28-29/30 under G1).
3. **HiMAT vs small-only is close, again.** Small-only reaches 0.30 m in 28/30 but needs the GPS waypoint to put the small tag in the down view: 2 runs aborted in SEARCH (tag never seen; touchdown 1.18 m and 5.48 m), 13/30 runs had LOST_LANDING episodes, and median time to land is 8-10 s longer. Perception-aware beats small-only on error (p 0.025), hard switch does not (p 0.43); success rates do not differ significantly.
4. **Surprise: HiMAT's error under G2 is already present at h_land.** For the 7 hard-switch runs above 0.15 m the error at h_land 0.4 m was 0.10-0.24 m, then the blind LAND segment added 0.05-0.21 m (seed 318: a 3 m GPS step glitch started 1.2 s before LAND entry; LAND segment drift 0.24 m). The G2 GPS error moves the EKF frame by ~0.4 m/s typical, and ArduPilot tracks velocity in that frame. I checked one candidate cause: across the 30 hard-switch runs the GPS-error rate in the 6 s before LAND is not clearly correlated with the error at h_land (Spearman 0.21, p 0.27; perception-aware 0.31, p 0.09), and only 1 run per method had a glitch edge inside LAND. The mechanism is not established; treat this as open.
5. Perception-aware is slightly better than hard switch here (median 0.063 vs 0.075 m, Wilcoxon p 0.043, McNemar p 0.69). One of 15 uncorrected tests, so it does not by itself lift C2 from "minor result".
6. Large-only fails under G2 as under G1 (blind bridging below the guidance tag's useful range): 2/30 at 0.10 m.
