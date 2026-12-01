# Tilt sweep at the certified height and start (h_app 4.0 m, start 8.0 m from the guidance tag), hard switch, seeds 301-320, n = 20 per tilt, n = 140 runs

- Tilts 37, 40.5, 43.5, 49.5, 52.5, 55 deg: batches c_tilt_sweep_certified_G1_<tilt>.
- 47.5 deg: the hard_switch runs of a_main_certified_G1 at the same seeds and commit.
- 55 deg is the top of the approved sweep range (window upper edge + 3 = 55.3).
- Produced by `analysis/campaign_report.py --sweep cameras.front.tilt_deg` (summary.csv, tables.md) and `analysis/campaign_figures.py` (fig_tilt_sweep.*).
- Completion: 140/140 runs completed with touchdown, 0 aborts, 0 back-offs.

## Notes (apply to every table here)
- Label **ArduPilot-SITL** (Copter-4.6.3 SITL + Gazebo Harmonic), GPS level G1 (Gauss-Markov sigma_h 0.45 m, tau 60 s), IMU noise on, render profile `campaign` (down 1440x1080, front 960x600, 15 Hz, detector processed_frac 1.0 in every run). All runs from clean commit 4ffc2de (`any_dirty` False in summary.csv).
- **Not bit-reproducible:** the same seed can differ by a few cm between repeats (timing-dependent scheduling of SITL, Gazebo and ROS). Paired comparisons use one run per (method, seed).
- **Descent speeds differ:** PLND-A / PLND-A-high descend in ArduPilot LAND at LAND_SPEED 0.5 m/s from 3 m / 6 m; HiMAT variants and small-/large-only approach at 4 m and descend at v_desc 0.3 m/s to h_land 0.4 m, then LAND.
- **Success:** primary touchdown <= 0.10 m from the landing-tag centre (ground truth), secondary <= 0.30 m, plus touchdown detected. Clopper-Pearson 95 % CIs. Paired tests: Wilcoxon signed-rank (touchdown error), exact McNemar (success <= 0.10 m); information only at this n.
- Sim images are ideal (no blur/noise); detection ranges are optimistic. Down camera resolution in these runs was 1440x1080 (the real B0445 is 1456x1088, see the project notes file, 2026-11-28).

## Predicted vs observed (fig_tilt_sweep.csv)
Predicted size-aware window at h 4 m, R 8 m: [40.55, 52.33] deg (geometry.feasibility_full_tag, effective tilt).

| mount tilt [deg] | predicted m_full [m] | m_full at mount - 3 [m] | observed co-visibility median (range) [s] | runs with zero co-visibility | time to acquire guidance median / max [s] | success <= 0.10 m [95 % CI] | touchdown err median [m] |
|---|---|---|---|---|---|---|---|
| 37 | -0.298 | -0.564 | 0.00 (0.00-0.00) | 20/20 | 0.05 / 0.05 | 20/20 [0.832, 1.000] | 0.041 |
| 40.5 | -0.004 | -0.255 | 0.07 (0.00-0.13) | 9/20 | 0.05 / 0.05 | 20/20 [0.832, 1.000] | 0.047 |
| 43.5 | +0.236 | -0.004 | 0.87 (0.40-1.07) | 0/20 | 0.05 / 0.05 | 20/20 [0.832, 1.000] | 0.044 |
| 47.5 | +0.542 | +0.314 | 1.17 (0.93-1.73) | 0/20 | 0.05 / 0.05 | 19/20 [0.751, 0.999] | 0.044 |
| 49.5 | +0.691 | +0.467 | 1.40 (1.07-2.13) | 0/20 | 0.05 / 0.25 | 20/20 [0.832, 1.000] | 0.036 |
| 52.5 | +0.909 | +0.691 | 1.73 (1.40-3.07) | 0/20 | 1.30 / 5.25 | 19/20 [0.751, 0.999] | 0.039 |
| 55 | +1.087 | +0.873 | 2.40 (1.47-4.40) | 0/20 | 5.05 / 8.05 | 16/20 [0.563, 0.943] | 0.044 |

All runs: success <= 0.30 m 20/20 at every tilt.

## Is the predicted window edge where failures start?
**No, not for landing success; yes, for the quantity each edge predicts.**

- **Lower edge (theta_min 40.55 deg, co-visibility):** observed co-visibility follows the predicted margin.
  - It is zero in 20/20 runs at 37 deg (m_full -0.30 m).
  - It is near zero at 40.5 deg (m_full -0.004 m; zero in 9/20 runs, median 0.07 s).
  - It is 0.87 s at 43.5 deg and rises steadily to 2.4 s at 55 deg.
  - But success stays 20/20 below the edge, because the constant-velocity track bridges the gap (see naive_vs_certified_G1).
- **Upper edge (theta_max 52.33 deg, acquisition at the start):** above it the guidance tag is not fully in view at the start.
  - The approach then begins with the forward search along the known approach line, so time to first acquisition jumps from 0.05 s (<= 49.5 deg) to 1.3 s median (52.5 deg) and 5.1 s median (55 deg, max 8.1 s).
  - At 52.5 deg (0.2 deg beyond the edge) the search was needed in some runs; the per-run search times are in the CSV.
  - The forward search turns "not acquirable" into a delay instead of a failure.
- **Success at 55 deg:** 16/20 [0.563, 0.943] vs 19-20/20 elsewhere. This is the only drop, the CIs overlap, and the cause is not analysed yet. The handoff happens later and lower at a steep tilt, which is plausible but unchecked.
- **Implication for the paper:** at this level of sim realism the certificate predicts *coverage* (co-visibility, immediate acquisition) correctly, but coverage is not necessary for success when gaps are below ~1 s. The value of the guarantee has to be shown where gaps are not bridgeable: lower detector rate, blur, wind, or GPS-free.
