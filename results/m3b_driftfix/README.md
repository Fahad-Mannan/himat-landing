# M3b: drift fix re-run (label ArduPilot-SITL)

Same paired batch as results/m3 (seeds 201-210, G0/G1, spawn offset 1.0 m / yaw 15 deg, IMU noise off),
after the drift-handling change (relative-observation error in ALIGN/DESCEND, CV tracks, velocity
feed-forward). Code fb72261, 40/40 clean, 40/40 successful. Raw: data/batches/m3b_driftfix_g0g1.
- summary.csv / paired.csv: analysis/compare_paired.py (perception_aware - hard_switch).
- before_after.csv: analysis/compare_batches.py data/batches/m3_g0g1/batch.csv
  data/batches/m3b_driftfix_g0g1/batch.csv (after - before, paired by variant, GPS level, seed).
Note: max_target_step is not comparable before/after: the logged target is now vehicle + latest relative
observation (per-frame noise included); before it was the smoothed local-frame tag estimate.
