# Batch B: detector rate (both cameras) 15 / 10 / 5 Hz, hard switch, certified and naive designs, G1, seeds 301-320, n = 20 per cell, n = 120 runs

Pre-registered 2026-11-28 (the project notes file), reported as it came out. No Pi bench rate was measured before launch, so no bench-rate cell.
- Certified (47.5 deg / 4 m / R 8 m, m_full +0.56 m): batches B_rate_certified_G1_10 and _5 (variant hard_switch); 15 Hz = seeds 301-320 of a_main_certified_G1.
  Tables: this folder (`analysis/campaign_report.py --sweep render_profiles.campaign.down.rate_hz --batch .../B_rate_certified_G1_10/batch.csv --batch .../B_rate_certified_G1_5/batch.csv --extra-batch .../a_main_certified_G1/batch.csv:hard_switch:15 --seeds 301-320 --out results/rate_certified_G1`).
- Naive (37 deg / 3 m / 11.35 m, m_full -0.21 m): batches B_rate_naive37_G1_10 and _5 (variant hard_switch_naive37); 15 Hz = hard_switch_naive37 in b_naive37_G1. Tables: results/rate_naive37_G1 (same command with those batches).
- detection_gaps_vs_rate.csv: per run, detection gap = first down ID 1 detection - last front ID 0 detection before it (0 = co-visible), from tags.csv via analysis/campaign_figures.detection_gap.

## Notes
- Label **ArduPilot-SITL**, G1 (sigma_h 0.45 m, tau 60 s), IMU noise on, front 960x600.
- **Confound:** the 10 and 5 Hz runs are from clean commit 2ed4aba with the down camera at **1456x1088**; the 15 Hz reference runs are from clean commit 4ffc2de at **1440x1080** (all `git_dirty` False). Rate is not the only difference between 15 Hz and the others; 10 vs 5 Hz is clean.
- Measured detector rates: 15.04 / 10.04 / 5.04 Hz on both cameras (median), processed_frac 1.0 in every run.
- **Not bit-reproducible:** the same seed can differ by a few cm between repeats. Paired comparisons use one run per (seed, rate).
- **Descent speeds:** HiMAT descends at v_desc 0.3 m/s to h_land 0.4 m, then LAND (PLND baselines, not in this batch, use LAND_SPEED 0.5 m/s from 3 m / 6 m).
- **Success:** touchdown <= 0.10 m (primary) / <= 0.30 m (secondary) from the landing-tag centre, touchdown detected; Clopper-Pearson 95 % CIs.

## Results (hard switch, n = 20 per cell)

| design | rate | success <= 0.10 m [95 % CI] | <= 0.30 m | td err median / p90 / max [m] | detection gap median / max [s] | runs with LOST_LANDING | back-offs |
|---|---|---|---|---|---|---|---|
| certified | 15 Hz* | 19/20 [0.751, 0.999] | 20/20 | 0.044 / 0.077 / 0.107 | 0 / 0 | 0 | 0 |
| certified | 10 Hz | 20/20 [0.832, 1.000] | 20/20 | 0.035 / 0.069 / 0.083 | 0 / 0 | 0 | 0 |
| certified | 5 Hz | 17/20 [0.621, 0.968] | 20/20 | 0.054 / 0.113 / 0.155 | 0 / 0 | 0 | 0 |
| naive | 15 Hz* | 15/20 [0.509, 0.913] | 20/20 | 0.053 / 0.118 / 0.129 | 0.47 / 0.60 | 0 | 0 |
| naive | 10 Hz | 17/20 [0.621, 0.968] | 20/20 | 0.056 / 0.114 / 0.128 | 0.45 / 0.70 | 0 | 0 |
| naive | 5 Hz | 19/20 [0.751, 0.999] | 20/20 | 0.067 / 0.083 / 0.178 | 0.60 / 0.80 | 2 | 0 |

\* other commit and down resolution (see Notes).

Paired touchdown-error differences vs 15 Hz (Wilcoxon, n = 20, information only): certified 10 Hz -0.008 m (p 0.027), 5 Hz +0.014 m (p 0.036); naive 10 Hz -0.003 m (p 0.70), 5 Hz +0.000 m (p 0.93).

## Findings
1. **Down to 5 Hz on both cameras, no landing failed at 0.30 m in either design (120/120).** No aborts, no back-offs.
2. **Certified design: co-visibility held at every rate** (detection gap 0 in 60/60 runs). The error grows slightly at 5 Hz (median +1.4 cm vs 15 Hz, 17/20 at 0.10 m); 10 Hz is slightly better than 15 Hz, so the trend is not monotonic, and the 15 Hz cell carries the commit/resolution confound. Differences of 1-2 cm are near the run-to-run repeatability.
3. **Naive design: every run had a gap (60/60), and every gap was bridged.** Gaps grow with frame interval (median 0.47 / 0.45 / 0.60 s, max 0.60 / 0.70 / 0.80 s at 15 / 10 / 5 Hz); 0.2 s of that at 5 Hz is frame quantisation. The constant-velocity track bridges up to 0.8 s here. 2 of 20 naive 5 Hz runs had a LOST_LANDING episode and recovered.
4. For C1 this says: within 5-15 Hz the certificate's guarantee is not what separates success from failure in this sim; the bridging capacity (gaps <= 0.8 s bridged) is. Large-only's failures (blind bridging over 6.7 s, results/main_certified_G1) bound it from the other side. Ideal sim images: real detection dropouts will lengthen gaps.
