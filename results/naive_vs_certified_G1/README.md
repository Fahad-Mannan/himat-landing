# Naive design (37 deg / 3 m) vs certified design (47.5 deg / 4 m): hard switch and perception-aware, seeds 301-320, n = 20 per cell, n = 80 runs

- Naive: batch b_naive37_G1 (configs *_naive37, --set cameras.front.tilt_deg=37 approach.altitude_m=3.0 approach.start_distance_m=11.35; size-aware margin m_full = -0.21 m).
- Certified: the same seeds from batch a_main_certified_G1 (m_full = +0.54 m).
- Produced by `analysis/campaign_report.py --batch data/batches/b_naive37_G1/batch.csv --batch data/batches/a_main_certified_G1/batch.csv --seeds 301-320 --out results/naive_vs_certified_G1` (summary.csv also lists the other four certified methods; ignore them here) and `analysis/campaign_figures.py` (fig_naive_vs_cert.*, per-run CSV with the detection gap).
- Completion: 40/40 naive runs completed with touchdown, 0 aborts, 0 back-offs, 0 landing-tag losses.

## Notes (apply to every table here)
- Label **ArduPilot-SITL** (Copter-4.6.3 SITL + Gazebo Harmonic), GPS level G1 (Gauss-Markov sigma_h 0.45 m, tau 60 s), IMU noise on, render profile `campaign` (down 1440x1080, front 960x600, 15 Hz, detector processed_frac 1.0 in every run). All runs from clean commit 4ffc2de (`any_dirty` False in summary.csv).
- **Not bit-reproducible:** the same seed can differ by a few cm between repeats (timing-dependent scheduling of SITL, Gazebo and ROS). Paired comparisons use one run per (method, seed).
- **Descent speeds differ:** PLND-A / PLND-A-high descend in ArduPilot LAND at LAND_SPEED 0.5 m/s from 3 m / 6 m; HiMAT variants and small-/large-only approach at 4 m and descend at v_desc 0.3 m/s to h_land 0.4 m, then LAND.
- **Success:** primary touchdown <= 0.10 m from the landing-tag centre (ground truth), secondary <= 0.30 m, plus touchdown detected. Clopper-Pearson 95 % CIs. Paired tests: Wilcoxon signed-rank (touchdown error), exact McNemar (success <= 0.10 m); information only at this n.
- Sim images are ideal (no blur/noise); detection ranges are optimistic. Down camera resolution in these runs was 1440x1080 (the real B0445 is 1456x1088, see the project notes file, 2026-11-28).

## Results

| method / design | n | observed co-visibility median [s] | detection gap median (range) [s] | success <= 0.10 m [95 % CI] | <= 0.30 m | touchdown err median / p90 / max [m] |
|---|---|---|---|---|---|---|
| hard switch, naive | 20 | 0.00 (20/20 runs zero) | 0.47 (0.27-0.60) | 15/20 [0.509, 0.913] | 20/20 | 0.053 / 0.118 / 0.129 |
| hard switch, certified | 20 | 1.17 | 0 (all runs) | 19/20 [0.751, 0.999] | 20/20 | 0.044 / 0.077 / 0.107 |
| perception-aware, naive | 20 | 0.00 (20/20 runs zero) | 0.43 (0.27-0.87) | 19/20 [0.751, 0.999] | 20/20 | 0.044 / 0.074 / 0.104 |
| perception-aware, certified | 20 | 1.20 | 0 (all runs) | 19/20 [0.751, 0.999] | 20/20 | 0.039 / 0.097 / 0.116 |

Detection gap = first down-camera ID 1 detection minus the last front-camera ID 0 detection before it.

Paired (certified - naive, same seed):
- Hard switch: median difference -0.010 m, certified better on 14/20 seeds, Wilcoxon p 0.006; success <= 0.10 m only-certified 4, only-naive 0, McNemar p 0.125.
- Perception-aware: -0.008 m, 13/20, p 0.60; McNemar 1/1, p 1.0.

## Reading
- **The certificate's prediction holds:** zero co-visibility in all 40 naive runs (predicted m_full < 0), and co-visibility with no detection gap in all 40 certified runs.
- **Surprising, flagged:** the missing co-visibility costs little in this sim. The constant-velocity track bridges a 0.27-0.87 s gap, and every naive run lands within 0.30 m. The only significant effect is hard switch's touchdown error (about 1 cm, p 0.006); success rates are not significantly different.
  - The perception-aware variant hides the gap (no difference).
  - Expect the effect to grow with longer gaps: slower detector rate on the Pi, image blur, wind. This is untested.
- **Confound:** the naive design also differs in approach height (3 vs 4 m) and start distance (11.35 vs 7.35 m). The tilt sweep (results/tilt_sweep_certified_G1) isolates tilt at fixed h 4 m, R 8 m.
