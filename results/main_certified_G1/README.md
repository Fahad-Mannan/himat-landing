# Main certified campaign (batch a_main_certified_G1): 6 methods, n = 30 each, n = 180 runs

Design: certified nominal (mount tilt 47.5 deg, h_app 4.0 m, start 8.0 m from the guidance tag, one-pad layout L_par -0.65 m), seeds 301-330, all methods paired on seed.
Produced by `analysis/campaign_report.py --batch data/batches/a_main_certified_G1/batch.csv --out results/main_certified_G1`; figures in `results/figures_certified_G1/` (fig_main_success, fig_main_error, fig_large_only).
Completion: 180/180 runs completed, 180/180 touchdowns detected, 0 aborts, 0 back-offs.

## Notes (apply to every table here)
- Label **ArduPilot-SITL** (Copter-4.6.3 SITL + Gazebo Harmonic), GPS level G1 (Gauss-Markov sigma_h 0.45 m, tau 60 s), IMU noise on, render profile `campaign` (down 1440x1080, front 960x600, 15 Hz, detector processed_frac 1.0 in every run). All runs from clean commit 4ffc2de (`any_dirty` False in summary.csv).
- **Not bit-reproducible:** the same seed can differ by a few cm between repeats (timing-dependent scheduling of SITL, Gazebo and ROS). Paired comparisons use one run per (method, seed).
- **Descent speeds differ:** PLND-A / PLND-A-high descend in ArduPilot LAND at LAND_SPEED 0.5 m/s from 3 m / 6 m; HiMAT variants and small-/large-only approach at 4 m and descend at v_desc 0.3 m/s to h_land 0.4 m, then LAND.
- **Success:** primary touchdown <= 0.10 m from the landing-tag centre (ground truth), secondary <= 0.30 m, plus touchdown detected. Clopper-Pearson 95 % CIs. Paired tests: Wilcoxon signed-rank (touchdown error), exact McNemar (success <= 0.10 m); information only at this n.
- Sim images are ideal (no blur/noise); detection ranges are optimistic. Down camera resolution in these runs was 1440x1080 (the real B0445 is 1456x1088, see the project notes file, 2026-11-28).

## Results (tables.md has the full table and all 15 paired comparisons)

| method | n | success <= 0.10 m [95 % CI] | <= 0.30 m [95 % CI] | touchdown err median / p90 / max [m] | time to land median [s] |
|---|---|---|---|---|---|
| HiMAT hard switch | 30 | 28/30 [0.779, 0.992] | 30/30 [0.884, 1.000] | 0.044 / 0.077 / 0.132 | 24.4 |
| HiMAT perception-aware | 30 | 29/30 [0.828, 0.999] | 30/30 [0.884, 1.000] | 0.043 / 0.097 / 0.116 | 23.2 |
| small-only | 30 | 29/30 [0.828, 0.999] | 30/30 [0.884, 1.000] | 0.036 / 0.058 / 0.126 | 24.7 |
| large-only | 30 | 6/30 [0.077, 0.386] | 12/30 [0.227, 0.594] | 0.370 / 0.663 / 1.008 | 23.6 |
| PLND-A (3 m) | 30 | 22/30 [0.541, 0.877] | 24/30 [0.614, 0.923] | 0.054 / 1.116 / 1.981 | 18.4 |
| PLND-A-high (6 m) | 30 | 29/30 [0.828, 0.999] | 30/30 [0.884, 1.000] | 0.035 / 0.067 / 0.100 | 24.4 |

Time to land is from the start of the core mission (CORE phase); PLND-A is faster because of the shorter path and faster descent.

## Findings to read with care
1. **HiMAT is not better than small-only or PLND-A-high here.** Hard switch vs small-only: Wilcoxon p 0.096, McNemar p 1.0; vs PLND-A-high: p 0.34, 1.0. Perception-aware vs hard switch: p 1.0 / 1.0. HiMAT beats PLND-A (3 m) (p 0.036 / 0.031 hard switch; 0.018 / 0.016 perception-aware) and large-only (p < 0.001).
   - Under G1 (0.45 m GPS error) with a 1 m survey error the GPS-only waypoint already brings the small tag into the down camera's view at 4 m (small-only) or 6 m (PLND-A-high).
   - HiMAT's advantage needs conditions where that fails: larger GPS/survey error, GPS-free, or a lower approach. That is the Saturday stress grid / GPS-free batch.
2. **Large-only (20 % success):** the error grows during blind bridging, not in the approach.
   - Median ground-truth horizontal error is 0.066 m when the guidance tag leaves both views (h ~2.4 m: on the 0.65 m pad the 0.75 m tag no longer fits in the down view), and 0.368 m at LAND entry, after a median 6.7 s on the constant-velocity track.
   - The drift rate is consistent with the G1 GPS drift of the EKF frame. Pilots (n = 2) had 0.14 / 0.24 m and under-estimated this. Per-run data: figures_certified_G1/fig_large_only.csv.
3. **PLND-A failures (8/30 over 0.10 m, 6/30 over 0.30 m):** in the six worst seeds the down camera saw the landing tag 0-34 times (vs ~200 in good runs), so survey + GPS error put the tag at or outside the 3 m footprint. Errors reach 2.0 m. PLND-A-high (6 m, larger footprint) has none.
4. Co-visibility columns for PLND methods are camera geometry (logged from ground truth), not used by those controllers.
