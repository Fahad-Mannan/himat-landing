# Pre-registered SITL test: AprilTag decimate 2 vs 1 in the field app (2026-11-29; label ArduPilot-SITL)

Plan written into the project notes file at 22:14, before the runs.
- Runs: field app (`--field-app`, 25 Hz pose/attitude), tracked descent, hard switch, field design, G1, paired seeds
  401-410. Decimate 2 (`HIMAT_DECIMATE=2`) vs 1, n = 10 each, 20 runs.
- Both arms: refine_edges on, 15 Hz detector cap (the new field defaults), threads 4 (as the SITL launch passes).
- Clean commit 6f65717 (camera fix 3939d4d + docs). Run between overnight-campaign runs (paused 22:17-22:50), one simulation at a time.
- Produced by `analysis/decimate_compare.py --data data/batches --out results/decimate_test` (runs.csv, summary.json).
  The decimate actually used is read from the app's camera events (2.0 / 1.0).
- Not bit-reproducible (up to ~6 cm same-seed).
- Descent: v_desc 0.3 m/s to h_land 0.8 m, then tracked descent at 0.5 m/s, LAND at 0.30 m.
- Success: touchdown within 0.10 / 0.30 m of the landing-tag centre.

| | decimate 2 | decimate 1 |
|---|---|---|
| completed / nominal state path | 10 / 10 | 10 / 10 |
| <= 0.10 m / <= 0.30 m | 9/10 / 10/10 | 9/10 / 10/10 |
| touchdown err median / p90 [m] | 0.047 / 0.083 | 0.055 / 0.097 |
| front ID 0: range at first detection, median (min-max) [m] | 7.13 (6.53-8.07) | 7.14 (6.54-8.09) |
| down ID 1: range at first detection, median (min-max) [m] | 4.30 (4.25-4.33) | 4.30 (4.26-4.34) |
| down ID 0: range at first detection, median (min-max) [m] | 4.08 (4.02-4.09) | 4.08 (4.06-4.10) |
| decision margin, median of runs / lowest p5 (front ID 0) | 203 / 203 | 203 / 203 |
| decision margin, median of runs / lowest p5 (down ID 1) | 196 / 196 | 196 / 196 |
| observations per run, median (front ID 0 / down ID 1) | 107 / 257 | 107 / 255 |

Paired decimate 2 - 1 touchdown error: median -0.022 m, decimate 2 better in 7/10, Wilcoxon p 0.38. First-detection
range difference (front ID 0): -0.004 m.

## Findings (with the caveat first)
- **SITL cannot show the cost of decimation here.** The images are ideal (no blur, noise, or exposure limits).
  - The first detections are set by GEOMETRY, not by the detector: the guidance tag is already in the front view at the
    start (about 7.1 m), and ID 1 is first seen when it enters the down view (about 4.3 m).
  - Decision margins saturate at about 200 in both arms.
  - So "no difference" means that decimate 2 does not hurt the controller with these geometries and perfect images. It
    does not show that the real detection range is unchanged.
- The real check is the Pi range test (field/BENCH_RANGE_TEST.md):
  - At 8 m the front tag is about 62 px full resolution, about 31 px on the decimated image used to find quads.
  - The sim placeholder limit is 30 px.
- In this set the tracked-descent median (0.047-0.055 m) is lower than in the 20:35 tracked-descent test on the same
  seeds (0.070 m). That earlier test ran before the 15 Hz cap and the touchdown guard; with n = 10 and ~6 cm repeat
  spread, this is not a measured improvement.
