# Pre-registered SITL check: field detection latency (2026-11-30; label ArduPilot-SITL)

Plan written into the project notes file at 2026-11-29 23:41, before the code and the runs.
- Runs: field app (`--field-app`, 25 Hz pose/attitude), tracked descent, hard switch, field design, G1, paired seeds
  401-410. Field detector settings in both arms (decimate 2, refine, 15 Hz cap).
- Arm "lat": a delay line in the app's camera workers holds every detection until image time + 75 ms (front) / 120 ms
  (down), the Pi 4 bench latencies (`HIMAT_LAT_FRONT_MS` / `HIMAT_LAT_DOWN_MS`). Arm "nolat": no added delay.
  n = 10 each, 20 runs.
- Run right after the overnight campaign (01:35-02:10), before the follow-up batch, one simulation at a time.
- Clean commits 53a3bdc / 2d04ec3: the second adds results only; no difference in field/, src/, sim/ or scripts/.
- Produced by `analysis/decimate_compare.py --data data/batches --arms fa_lat_G1:lat,fa_lat0_G1:nolat --out
  results/latency_test` (runs.csv, summary.json).
- Not bit-reproducible (up to ~6 cm same-seed). Descent: v_desc 0.3 m/s to h_land 0.8 m, then tracked descent at
  0.5 m/s, LAND at 0.30 m. Success: touchdown within 0.10 / 0.30 m.

| | field latency (75 / 120 ms) | no added latency |
|---|---|---|
| measured image -> app latency p50, median of runs: front / down | **75.6 / 120.8 ms** | 27.8 / 25.2 ms |
| completed / nominal state path | 10 / 10 | 10 / 9 |
| <= 0.10 m / <= 0.30 m | 9/10 / 10/10 | 9/10 / 10/10 |
| touchdown err median / p90 [m] | 0.048 / 0.081 | 0.043 / 0.075 |
| front ID 0 first-detection range, median (min-max) [m] | 7.13 (6.51-8.08) | 7.13 (6.55-8.09) |
| down ID 1 first-detection range, median (min-max) [m] | 4.30 (4.27-4.33) | 4.30 (4.25-4.33) |
| decision margin median (front ID 0 / down ID 1) | 203 / 196 | 203 / 196 |
| observations per run, median (front ID 0 / down ID 1) | 108 / 256 | 107 / 264 |

Paired lat - nolat touchdown error: median -0.0001 m, lat better in 5/10, Wilcoxon p 1.0. The one non-nominal path
(nolat, seed 407) lost the landing tag in DESCEND above h_land, backed off, re-approached and landed 0.015 m from the
tag; it is in the arm WITHOUT added latency.

## Finding
**No problem.** With the field latencies held in SITL, landing precision, state paths, first detections and margins are
unchanged at n = 10. This matches the design: observations carry the image time, the pose is looked up at that time,
the motion since the image is added back, and the freshness and tracked-descent timers count from the image time.

Caveat: ideal sim images, G1 only, n = 10. A wrong image TIMESTAMP on the Pi, not latency, remains the thing to watch;
bench_detect reports the latency clock.
