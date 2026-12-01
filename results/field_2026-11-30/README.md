# Field results 2026-11-30 (label `field`)

Raw logs: `~/himat/data/field/2026-11-30/` (git-ignored; run folders from the Pi, console logs, `bin/` dataflash).
No GPS coordinates are read into or written by any script here: positions are EKF-local only.

Code flown:
- Morning: F01 observe (hand-carried), F02 hover and F03 passes, observe mode. The Pi ran main 3d2b1a9.
- Afternoon: G01 and G01b ground tests, then F04–F19 autonomous runs. The Pi ran fix-z-ground c32ec13.
- Autonomous command: `--allow-commands --pilot-takeoff --tracked-descent --gcs-text`.

## Reproduce (in this order)
```
D=~/himat/data/field/2026-11-30; F=results/field_2026-11-30
python analysis/process_field_runs.py --runs $D --datasheet $F/field_datasheet_manual.csv --out $F
python analysis/field_passes.py --runs $D --bin $D/bin/*.bin --out $F/passes
python analysis/field_touchdown_estimate.py --runs $D --bin $D/bin/2026-11-30_16-11-24.bin $D/bin/2026-11-30_16-48-23.bin \
    --runs-csv $F/field_runs.csv --out $F/touchdown_estimate
python analysis/field_touchdown_estimate.py --sitl ~/himat-zfix/data/runs/zeq/off_0 ~/himat-zfix/data/runs/zeq/off_10.2 \
    data/batches/fa_lat0_G1/runs data/batches/fa_lat_G1/runs data/batches/fa_dec2_G1/runs data/batches/fa_td_G2/runs \
    --out $F/touchdown_estimate          # SITL validation -> sitl_validation.csv, sitl_validation_summary.json
python analysis/field_run_report.py --runs $D --field-dir $F
python analysis/field_flight_dynamics.py --runs $D --bin-dir $D/bin --estimate $F/touchdown_estimate/touchdown_estimate.csv \
    --out $F/flight_dynamics.csv
python analysis/field_front_rate_bins.py --runs $D --out $F/front_rate_bins.csv
python analysis/field_figures.py --runs $F/field_runs.csv --passes $F/passes/passes.csv \
    --estimate $F/touchdown_estimate/touchdown_estimate.csv --exclude-runs 2026-11-30_F01_observe --out $F/figures
```

## Files
| file | content |
|---|---|
| field_datasheet_manual.csv | Fahad's manual touchdown values. Inches converted at 2.54 cm/in; verbatim text kept. "Perfect" is stored as an upper bound (touchdown_err_max_cm 2.54) with no direction. F04 and F12 have a magnitude only. Where only "left/right" was given, fwd = 0. |
| field_runs.csv, summary.json | process_field_runs.py output, one row per run. Upper bounds are flagged in touchdown_err_is_upper_bound. |
| passes/passes.csv, hover.csv, summary.json | field_passes.py output. The pad axis and spacing come from down-camera frames that contain both tags; the clock offset to each .bin comes from a per-log consensus. |
| touchdown_estimate/touchdown_estimate.csv | Log-based touchdown estimate per run, with uncertainty components; the flight map; .bin cross-checks. |
| touchdown_estimate/touchdown_estimate_summary.json | Ranges quoted in the paper, and the manual-vs-estimate agreement. |
| touchdown_estimate/flight_timeline.csv | Every arm cycle in the afternoon logs: modes with reason, battery messages, EKF and baro change from arm to disarm, and the mapped run. |
| touchdown_estimate/sitl_validation.csv, sitl_validation_summary.json | The same estimator run on SITL field-app runs and checked against Gazebo ground truth. |
| run_report.csv, run_report.md | Per-run report (item 4 of the request). |
| flight_dynamics.csv | Dataflash window under companion control: throttle, attitude error, velocity lag, battery, vibration. |
| front_rate_bins.csv | Front ID 0 detections in 5 s bins, every run. |
| figures/ | fig_field_touchdown(.pdf/.png), fig_field_touchdown_compare, fig_field_passes, field_runs_table.tex/.csv, field_passes_table.tex/.csv, figures.json (incl. passes_summary). |

## Results (field unless marked)

### Flights
The afternoon logs contain 17 GUIDED flights and 3 short ground arms (flight_timeline.csv):
- 16 GUIDED flights map 1:1 to F04–F19.
- One GUIDED flight had no app running: arm at 1577 s in log 16-11-24, LAND by RC. It came right after F04.
- The 3 ground arms are G01b at 935 s and two at 1304 s and 1322 s.
- Batteries:
  - Battery 1 (log 16-11-24) flew F04, the no-app flight, and F05–F08.
  - Battery 2 (log 16-48-23) flew F09–F19.

### Ground tests
- G01: the app found no FCU heartbeat and exited (events: no_fcu).
- G01b:
  - Arming froze the ground reference (−1.50 m) and the app reported "alt low".
  - GUIDED was selected at 954.9 s (log time), after disarming at 945.1 s. The app stayed in WAIT_GUIDED.
- **GUIDED while armed on the ground was not exercised in the field ground test** (covered by unit tests and SITL only; Fahad: no re-test).

### Touchdown, manual (coarse; tape or eye, inch resolution) — HEADLINE uses all 16 runs (Fahad's decision)
- All 16 autonomous runs: 11/16 within 0.10 m, CP [0.41, 0.89]; 15/16 within 0.30 m, CP [0.70, 0.998]. Median under
  about 2.5 cm (7 of 16 are upper bounds). F08 and F19 ended in the battery low-capacity failsafe (see below).
- Secondary, the 14 runs flown to touchdown by the app: 11/14 [0.49, 0.95] and 14/14 [0.77, 1.00].
- F11 measured 4 in = 0.102 m, on the 0.10 m threshold at the measurement's resolution.
- Sideways-only entries (F08, F11, F14, F15, F17, F18): no forward/back offset, confirmed by eye. F04 and F12: total only.
- F17 corrected by Fahad (2026-11-30 20:20): about 8 in left (20.3 cm), first reported 5 in left. Counts unchanged.
- SITL comparison: the same software in SITL (fix@0, G1, n = 10) landed 9/10 within 0.10 m and 10/10 within 0.30 m, median 0.039 m (results/z_offset_equivalence).

### Conditions (by feel, no instrument; Fahad)
- Morning 12:00-13:15: no wind, sunny, sun high in the south, no glare.
- Afternoon 16:00-17:05: almost no wind, a few light gusts; low sun in the south-west behind the approach; sunset ~16:55,
  so F14-F19 flew near or after sunset in fading light.

### Tracked descent
- 13/14 ended on the height rule; LAND was requested at an h_est of 0.25–0.29 m.
- 1/14 (F12) ended on the touchdown guard, at 0.69 m.
- None ended on the 2 s timer.

### Touchdown, log-based estimate
- Method: landing-tag position at its last down-camera detection, plus the EKF horizontal motion until touchdown, taken at the start of the height plateau.
- σ, autonomous runs: 0.035–0.458 m, median 0.13 m.
- After touchdown the EKF position kept moving by 0.04–0.44 m (median 0.21 m) while the vehicle sat on the ground.
- Agreement with manual: within 2σ in 16/16 runs, within 1σ in 13/16 (14/16 before the F17 correction).
- SITL validation, G1, n = 50: |est − gt| median 0.059 m, p90 0.131 m; 35/50 within 1σ, 46/50 within 2σ; 41/50 on the correct side of 0.10 m.
- SITL validation, G2, n = 10: |est − gt| median 0.111 m, p90 0.305 m.
- **The estimate cannot grade 0.10 m.** The manual values are the reported outcome.

### Hand-overs
Autonomous approaches, n = 17; F19 has two (figures.json passes_summary):
- Co-visible in 14/17, CI [0.57, 0.96]. The gaps were 0.13, 0.20 and 0.41 s, all bridged.
- The certificate (at flown h and own θ_eff) was positive for all 17.
- **Observed overlap was below the certificate in 9/17**: obs − cert median −0.10 m, range −0.82 to +0.42 m. SITL had 0/20 below.
- Tag-corner projection: bias +0.02 m, median |error| 0.16 m.
- First down detection at 3.5–5.5 m (median 4.2); θ_eff 46.8–53.1 deg.

Morning observe passes, n = 3:
- +0.37 m at 3.6 m and +0.12 m at 2.5 m (certificate +0.66 and +0.31 m).
- A 0.28 s gap at 2.0 m (certificate +0.28 m).
- F01 was hand-carried and is excluded.

### Pad geometry from the images
- Spacing 0.655 m in every afternoon run, and 0.74 m in the morning (passes/summary.json pad_spacing_m).
- The pad axis agrees with the tag yaw within 1 deg.
- The repo layout's heading is a placeholder, so all along-track numbers use this measured axis.

### Pilot hand-over height
- Tag-derived height at the switch to GUIDED: 5.3–6.7 m.
- EKF height above the ground reference + 0.22 m was lower by 0.22–1.38 m.
- The front-to-down hand-off came 4.6–6.6 s later, before the controller (|vz| ≤ 0.5 m/s) reached 4.0 m.

### EKF height
- At co-visibility the front-camera and down-camera heights agree within 0.14 m (median −0.09).
- In the EKF frame the landing-tag plane moved by −0.26 to +1.84 m within a flight.
- EKF height change on the ground, arm to disarm: −0.91 to +1.70 m. Baro over the same interval: −0.79 to +0.32 m.
- Parameter file: EK3_SRC1_POSZ 1 (baro), EK3_SRC1_VELZ 3 (GPS), EK3_SRC_OPTIONS 1. This is a candidate cause; it was not tested.

### Front detection before the hand-over
- Afternoon, 7–10.5 m range: median 0.95 of the 15 Hz cap (31 bins). In 3 still hovers it was 0.92–1.00, with margin 108–156 and 40–47 px.
- Morning F02, same ranges: median 0.47 (9 bins). Cause not established.

### Companion computer (in flight)
- Detections:
  - Front ID 0 in approach: median 0.995 of the cap.
  - Down ID 1 in align and descend: median 0.99.
- Latency, image to app (per-run p50):
  - Front 57–77 ms.
  - Down 79–110 ms.
- Decision margins: front 121–159, down 164–167.
- **Pi CPU temperature and throttling were not logged.**

## Off-nominal runs

### F08 and F19: battery low-capacity failsafe
Trigger and timing:
- BATT_LOW_MAH 660 of 3300 mAh; the failsafe fired at 2641 mAh used; action LAND.
- Each was the last flight on its battery.
- It switched to LAND in DESCEND at 1.32 m (F08) and 1.06 m (F19); the app latched OVERRIDE.
- LAND held height for 4.7 and 4.8 s, then descended blind.
- Blind segment: 5.3 and 4.9 s. Manual result: 0.38 and 0.18 m.

F08: the vehicle was 0.20 m right of the tag at its last detection.

F19 had a growing lateral oscillation before the failsafe:
- It lost the tag 5 times and backed off twice.
- err_est reached 1.84 m and v_cmd reached 0.95 m/s; other runs stayed at or below 0.48 m and 0.48 m/s.
- In the dataflash log, velocity lag, attitude error and throttle are in the range of the other runs.
- Cause not established.

### F04: 0.18 m (manual)
Why it landed off:
- At its last detection (0.90 m) the vehicle was 0.10 m left of the tag.
- The tracked descent requested LAND when the EKF height reached 0.26 m. The tag-derived estimate was then 0.45 m; the rule uses the lower of the two.
- Blind segment: 2.2 s.

The "1.4 m at DONE":
- This is the EKF height above the ground reference, back on the ground.
- The reference was frozen at the first of three arms: two short ground arms came before the flight.
- In that interval the EKF height changed by +1.70 m while the baro changed by −0.79 m.
- The landing logic does not use it.

### F12: touchdown guard at 0.69 m
- Over the guard's 0.3 s window, EKF vz was −0.10 m/s while the tag-derived rate was −0.24 m/s.
- At the LAND request in the other runs, EKF vz was −0.35 to −0.79 m/s.
- This is the known guard defect; the fix is on branch posthoc-td-fixes and was not flown. Here it was triggered by EKF vz under-reading the descent near the ground.
- Manual result: 2 in.

### F16–F18
Each lost the landing tag once in ALIGN and reacquired it.

## Caveats
- One day, one site, one pad. Wind and light were not recorded.
- The manual touchdown is coarse: 9 of 16 have no direction.
- n is small for every rate; CP intervals are given.

## Code versions (git tags)
field-2026-11-30-morning (3d2b1a9), field-2026-11-30-afternoon (c32ec13), sim-* tags for each simulation batch,
posthoc-td-fixes-2026-11-29 (POST-HOC, not flown), analysis-field-2026-11-30 (these scripts and outputs).
