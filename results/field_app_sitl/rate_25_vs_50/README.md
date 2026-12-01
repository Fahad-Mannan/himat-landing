# Field app: pose/attitude at 25 Hz vs 50 Hz, plus the GCS text cue (2026-11-29; label ArduPilot-SITL)

**Setup:**
- Inserted between runs of the overnight campaign: its run_batch was paused (SIGSTOP) after a run finished, and resumed
  afterwards. The two never simulated at the same time.
- Run from the dev worktree, clean commit fa8b7e2.
- Field app (`--field-app`), hard switch, field design: tilt 49 deg, h_app 4 m, R_start 7 m, calibrated cameras
  (equivalent pinhole), measured lever arms, h_land 0.8 m. G1, seeds 401-410, n = 10 per rate.
- The rate is set with `HIMAT_STREAM_HZ`: the app requests LOCAL_POSITION_NED and ATTITUDE with SET_MESSAGE_INTERVAL.
  Received in the app (app_stop `rx_rates_hz`, median over runs): 24.88 / 24.87 Hz and 49.75 / 49.74 Hz. The request
  overrides SITL's SR0 rate of 50 Hz.
- Pairs: `analysis/field_app_compare.py --ros fa_rate50_G1 --app fa_rate25_G1` (columns "ros" = 50 Hz, "app" = 25 Hz)
  -> pairs_25_vs_50.csv.
- Runs are not bit-reproducible (up to ~6 cm same-seed). HiMAT descends at v_desc 0.3 m/s to h_land 0.8 m, then
  ArduPilot LAND at 0.5 m/s.

## 25 Hz vs 50 Hz (n = 10 pairs)

| | 25 Hz | 50 Hz |
|---|---|---|
| completed / state path nominal | 10 / 10 | 10 / 10 |
| touchdown err median / p90 / max [m] | 0.124 / 0.192 / 0.280 | 0.123 / 0.226 / 0.292 |
| <= 0.10 m / <= 0.30 m | 4/10 / 10/10 | 4/10 / 10/10 |
| err at h_land (0.8 m) median [m] | 0.057 | 0.055 |
| CORE -> ALIGN median [s] | 5.10 | 5.23 |
| time to land from CORE median [s] | 23.2 | 23.0 |
| pose lookups extrapolated (<= 50 ms) | 29 % | 0 % |
| median image-to-pose time gap | 9.9 ms | 5.0 ms |

- State path identical in 10/10 pairs; no back-offs.
- Paired 25 - 50 Hz touchdown error: median -0.016 m. 25 Hz was worse in 4/10 pairs; Wilcoxon p 0.77.
- **No detectable difference at n = 10.** At 25 Hz the pose lookup extrapolates more often, but always within its
  50 ms limit, and the outcome does not change.

## TELEM2 load at 115200 baud (8N1: 11 520 B/s per direction, full duplex)
MAVLink2 frame = 12 bytes + payload.

| direction | messages | 25 Hz | 50 Hz |
|---|---|---|---|
| FC -> Pi | LOCAL_POSITION_NED 40 B + GLOBAL_POSITION_INT 40 B (SR2_POSITION) + ATTITUDE 40 B + AHRS2 36 B (SR2_EXTRA1; GCS_PID_MASK 0) per cycle, HEARTBEAT 21 B at 1 Hz | 3.9 kB/s = **34 %** | 7.8 kB/s = **68 %** |
| Pi -> FC | SET_POSITION_TARGET_LOCAL_NED 65 B at 20 Hz (+ rare commands / STATUSTEXT) | 1.3 kB/s = 11 % | 11 % |

## GCS text cue routed through ArduPilot (one run, seed 411, `HIMAT_GCS_TEXT=1`)
- The app (SITL SERIAL0) sent "HiMAT active" (severity 5) at CORE entry.
- A fake GCS on SITL SERIAL2 (analysis/sitl_gcs_listener.py: sends GCS heartbeats as 255/190) received it, forwarded
  by ArduPilot's MAVLink routing with source 245/191. It was received together with the vehicle's own texts (source
  1/1).
- Not tested here: how Mission Planner displays a STATUSTEXT from a different system id (245) than the vehicle (13).
  See the field README note.

## Side finding: the blind LAND segment from h_land 0.8 m (same runs)
- LAND-segment drift (ground truth, h_land -> touchdown): median 0.06 m, p90 0.14-0.16 m.
- With h_land 0.4 m in earlier G1 runs it was median 0.017-0.018 m, p90 0.03 m (fieldapp2 n = 15 + 15, C_ref_gps_G1
  n = 20).
- Touchdown <= 0.10 m: 4/10 here vs 14-19 of 15-20 before.
- Different seeds and commits, so this is not a controlled comparison, but the drift difference is large.
- The pre-registered overnight batch (h_land 0.8 m) will quantify it on paired seeds.
