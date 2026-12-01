# Batch C: GPS-free mode (M6), hard switch and perception-aware, certified nominal, G1, seeds 301-320, n = 20 each, n = 40 runs

Pre-registered 2026-11-28 (the project notes file), reported as it came out.
Produced by `analysis/campaign_report.py --batch data/batches/C_gpsfree_certified_G1/batch.csv --out results/gpsfree_certified_G1`; GPS reference numbers below computed from data/batches/a_main_certified_G1/batch.csv (same variants, seeds 301-320).
Completion: 40/40 completed with touchdown, 0 aborts, 0 back-offs, 0 landing-tag losses; all 40 took the same state path (SEARCH_GUIDANCE, APPROACH, HANDOFF, ALIGN, DESCEND, LAND).

## What "GPS-free" means here (sim result, SITL only)
GPS until the guidance tag is acquired (10 front observations of ID 0 within 2 s); then the tag map is frozen in the EKF local frame, tag-derived vehicle position is sent as vision_pose (VISO_TYPE 1, EK3_SRC2_POSXY 6, VELXY 0, POSZ baro, yaw compass), the EKF source set is switched to 2 (MAV_CMD_SET_EKF_SOURCE_SET), and SITL GPS is disabled (SIM_GPS_DISABLE 1). Uses no ground truth. The vehicle is GPS-free for the rest of the flight.
- Source switch acknowledged in 40/40 runs, median 0.7 s after the core mission start (max 1.6 s). The map froze ~0.3 s before CORE (guidance tag already in view at the end of takeoff).
- Fraction of the core mission flown GPS-free: median 0.97 (min 0.94) for both variants.

## Notes
- Label **ArduPilot-SITL**, G1 (sigma_h 0.45 m, tau 60 s) before the switch, IMU noise on, render profile `campaign` with the down camera at 1456x1088, both cameras 15 Hz (processed_frac 1.0). Clean commit 2ed4aba (all 40).
- **Confound:** the GPS reference runs (a_main_certified_G1) are from commit 4ffc2de with the down camera at 1440x1080. The paired comparison below is GPS-free vs GPS on the same seeds, but not on the same commit/resolution.
- **Not bit-reproducible:** the same seed can differ by a few cm between repeats.
- **Descent speeds:** HiMAT descends at v_desc 0.3 m/s to h_land 0.4 m, then LAND (PLND baselines use LAND_SPEED 0.5 m/s from 3 m / 6 m; no PLND runs in this batch).
- **Success:** touchdown <= 0.10 m / <= 0.30 m from the landing-tag centre, touchdown detected; Clopper-Pearson 95 % CIs.
- Ideal sim images; the vision position quality is optimistic relative to the field.

## Results (n = 20 per variant)

| variant | success <= 0.10 m [95 % CI] | <= 0.30 m | td err median / p90 / max [m] | err at h_land median [m] | time to land median [s] |
|---|---|---|---|---|---|
| hard switch, GPS-free | 20/20 [0.832, 1.000] | 20/20 | 0.012 / 0.019 / 0.032 | 0.009 | 24.8 |
| perception-aware, GPS-free | 20/20 [0.832, 1.000] | 20/20 | 0.013 / 0.023 / 0.031 | 0.011 | 23.3 |
| hard switch, GPS (ref.) | 19/20 | 20/20 | 0.044 median | 0.040 | - |
| perception-aware, GPS (ref.) | 19/20 | 20/20 | 0.039 median | 0.033 | - |

Paired GPS-free - GPS (same seed, Wilcoxon, n = 20): hard switch -0.035 m (19/20 seeds better GPS-free, p 2e-5); perception-aware -0.028 m (20/20, p 2e-6). Hard switch vs perception-aware GPS-free: -0.003 m, p 0.39.

## Findings (flagged before interpretation)
1. **Surprise: GPS-free lands 3-4x more precisely than with GPS (G1)**, median 1.2-1.3 cm vs 3.9-4.4 cm, on every seed but one. The error is already smaller at h_land (0.9 vs 4.0 cm) and the blind LAND segment drifts less (median 0.4 vs 1.9-2.1 cm).
   Likely reason (consistent with the M3 drift analysis, not proven by a dedicated test): with GPS, the GPS error moves the EKF local frame and ArduPilot tracks commanded velocity in that drifting frame; with tag external nav the EKF frame is tied to the tag map, so the frame does not drift relative to the pad. Same-commit evidence: hard switch with GPS at commit 2ed4aba / 1456 px in batch B (same seeds, but 10 and 5 Hz) had median 0.035 / 0.054 m, so the gap is not explained by the commit or resolution change; a same-commit 15 Hz G1 hard_switch rerun would settle it (done 2026-11-29: it does, see below).
2. Hard switch and perception-aware are indistinguishable GPS-free (p 0.39); C2 stays minor.
3. This is the C3 sim result: GPS-free tag navigation is feasible in SITL with the certified design, 40/40 within 0.10 m. Field validity depends on real detection quality and the vision-position latency (VISO_DELAY_MS 30 here).

## Added 2026-11-29: same-commit GPS reference (confound check, pre-registered by Fahad before the run)
Batch C_ref_gps_G1: hard_switch + perception_aware WITH GPS, G1, seeds 301-320, render profile `campaign` (down 1456x1088,
15 Hz), same spawn settings, n = 20 each, clean commit c6cb625 (all 40 completed, `git_dirty` False, detector 15.04 Hz,
processed_frac 1.0). Batch C ran at 2ed4aba; between the two commits only src/himat_bringup/launch/sim_stack.launch.py
changed in src/ and sim/, and only in the field-app branch (not used by these runs), so this is a same-code comparison.

| variant | GPS (same commit): td err median / p90 / max [m] | <= 0.10 m | GPS-free (batch C) median [m] | paired GPS-free - GPS, median [m] | GPS-free better seeds | Wilcoxon p |
|---|---|---|---|---|---|---|
| hard switch | 0.043 / 0.079 / 0.113 | 19/20 | 0.012 | -0.033 | 20/20 | 2e-6 |
| perception-aware | 0.035 / 0.070 / 0.117 | 19/20 | 0.013 | -0.020 | 18/20 | 2e-4 |

- The same-commit GPS runs reproduce the earlier 4ffc2de / 1440 px reference (paired difference -0.0002 m, p 0.98, and
  -0.002 m, p 0.93): the commit and resolution change did not move the GPS result.
- **Conclusion: the GPS-free advantage is not a confound.** In this sim, tag external navigation lands 2-3 cm closer
  than GPS (G1) on the same seeds. With GPS, the error is already present at h_land (median 0.038 / 0.030 m vs 0.009 /
  0.011 m GPS-free) and the blind LAND segment drifts more (0.017 / 0.024 m vs 0.004 m).
- Figure: results/figures_overnight_2026-11-28/fig_C_gpsfree.* (uses this same-commit reference).
