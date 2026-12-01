# Field app (ROS-free) vs ROS controller in SITL: hard switch, certified nominal, G1

**Current result (2026-11-29): n = 15 pairs, seeds 301-315, commit d13688a: no difference** (section "Paired runs after
the timestamp fix"). The first test below (n = 5, commit 9d14233) showed a ~4 cm gap that came with a SITL-only image
timestamp bug in the app's Gazebo camera adapter, found by the same-images comparison.

# First test (2026-11-29 00:26, n = 5 pairs, seeds 301-305, commit 9d14233; superseded)

Purpose: check that the Pi field app (field/himat_field/app.py: picamera2/OpenCV camera workers -> AprilTag C library ->
FieldLocalizer PnP -> the unchanged HimatCore -> pymavlink GUIDED velocity setpoints) flies the same mission as the ROS stack
(apriltag_ros -> tag_localizer -> himat_control via MAVROS) before it touches hardware.
- ROS: `scripts/run_batch.py --name fieldapp_ros_G1 --config src/himat_control/config/hard_switch.yaml --gps-level G1 --seeds 301,302,303,304,305 --profile campaign --set spawn.offset_max_m=1.0 --set spawn.yaw_max_deg=15`
- App: the same with `--field-app --name fieldapp_app_G1`. In SITL the app reads the Gazebo cameras over gz-transport (`--source gz`), talks MAVLink on tcp:5760 instead of MAVROS, and runs with `--allow-commands --sitl`. Pilot run (data/batches/fieldapp_pilot, seed 301, 8.4 cm, nominal path) not counted.
- `analysis/field_app_compare.py --ros data/batches/fieldapp_ros_G1/batch.csv --app data/batches/fieldapp_app_G1/batch.csv --out results/field_app_sitl` -> pairs.csv, summary.json.

## Notes
- Label **ArduPilot-SITL** (Copter-4.6.3 SITL + Gazebo Harmonic), G1 (sigma_h 0.45 m, tau 60 s), IMU noise on, render profile `campaign` (down 1456x1088, front 960x600, 15 Hz). All 10 runs from clean commit 9d14233 (same commit for both arms).
- **Not bit-reproducible:** the same seed can differ by a few cm between repeats; at n = 5 differences of a few cm are within that.
- **Descent speeds:** both arms are HiMAT hard switch: v_desc 0.3 m/s to h_land 0.4 m, then ArduPilot LAND (PLND baselines, not in this test, use LAND_SPEED 0.5 m/s from 3 m / 6 m).
- **Success:** touchdown <= 0.10 m / <= 0.30 m from the landing-tag centre (Gazebo ground truth).
- Event times of the app are mapped to sim time (t_sim from the gz /clock in events.jsonl) so CORE -> ALIGN timing is comparable.
- The coverage logger's *observed* co-visibility reads the ROS apriltag detections, which do not exist in app runs (apriltag nodes are not launched), so `covis_observed_s` = 0 for the app is a missing metric, not a result.

## Results (n = 5 pairs)

| seed | touchdown err ROS / app [m] | err at h_land ROS / app [m] | state path | time to land from CORE ROS / app [s] | CORE -> ALIGN ROS / app [s] |
|---|---|---|---|---|---|
| 301 | 0.090 / 0.069 | 0.089 / 0.047 | app had one LOST_LANDING (0.8 s), recovered | 24.1 / 24.9 | 5.35 / 5.47 |
| 302 | 0.035 / 0.075 | 0.022 / 0.060 | identical | 24.8 / 24.7 | 6.45 / 6.47 |
| 303 | 0.041 / 0.043 | 0.024 / 0.038 | identical | 24.4 / 25.8 | 5.50 / 5.68 |
| 304 | 0.007 / 0.085 | 0.007 / 0.073 | identical | 25.7 / 25.1 | 6.35 / 6.38 |
| 305 | 0.072 / 0.116 | 0.068 / 0.085 | identical | 26.4 / 25.8 | 6.55 / 6.68 |

Summary: 5/5 completed in both arms; success <= 0.10 m ROS 5/5, app 4/5 (seed 305 at 0.116 m); <= 0.30 m 5/5 both. Touchdown error median ROS 0.041 m, app 0.075 m (paired app - ROS median +0.039 m, max |diff| 0.078 m, Wilcoxon p 0.19, information only). Time to land median 24.8 / 25.1 s. CORE -> ALIGN median 6.35 / 6.38 s (app 0.02-0.18 s later in every pair). State path identical in 4/5. App detection rate 15.0 Hz on both cameras; pose lookup never extrapolated, median |image - pose| time 4-5 ms.

## Findings (flagged before interpretation)
1. **The field app flies the mission end to end against SITL**: same states, same handoff timing to within 0.2 s, same time to land, no back-offs or aborts. The app's command path (arm, takeoff, GUIDED velocity + yaw, LAND) worked unchanged from the unit-tested logic.
2. **The app lands a few cm worse than ROS in 4/5 pairs** (median +3.9 cm), and the difference is already present at h_land, so it comes from tracking during ALIGN/DESCEND, not the blind LAND segment. n = 5 cannot separate this from run-to-run variation (p 0.19), but the direction is consistent. Candidates, not yet tested: image timestamping (the app uses receipt time minus Gazebo sim age; ROS uses the image header stamp), the app's pose source (LOCAL_POSITION_NED + ATTITUDE at 50 Hz vs MAVROS), and control-loop timing in the app.
3. Before the field: (a) more pairs (>= 20) to see whether the gap is real; (b) a per-frame comparison of app vs ROS tag observations in one run (both detectors on the same images) to isolate the localizer from timing; (c) bench timestamp check on the Pi (the project notes file, "Timestamps"). The app was not run on the Pi or connected to the Pixhawk.


# Same-images comparison (item 3, 2026-11-29; label ArduPilot-SITL)
`scripts/run_once.py --field-app-shadow`: the ROS stack flies (apriltag_ros -> tag_localizer -> himat_control via MAVROS);
the field app runs in OBSERVE mode (sends nothing) on the same Gazebo images, reading MAVLink from SITL SERIAL2
(tcp 5763). `analysis/field_app_shadow_compare.py` matches frames per (camera, tag) on sim time (app image times are
mapped to sim time with the median offset of its event stamps; match window 34 ms) and compares with Gazebo ground truth.
Hard switch, G1, seed 306, n = 1 run (shadow_s0306: before the fix, 604 matched frames; shadow_s0306_fixed: after, 482).

| quantity (per matched frame) | down ID 1, before fix | down ID 1, after fix | front ID 0, before | front ID 0, after |
|---|---|---|---|---|
| app image time - ROS stamp, median (p90 abs) [ms] | +22 (33) | +1 (10) | +1 (7) | -8 (16) |
| app - ROS range, median (p90 abs) [mm] | -0.2 (19) | 0.0 (1) | -0.2 (1) | +0.2 (32) |
| tag relative to vehicle vs ground truth, ROS, median [m] | 0.016 | 0.014 | 0.063 | 0.061 |
| same, app, median [m] | 0.016 | 0.019 | 0.059 | 0.056 |
| app - ROS relative position, median (p90) [m] | 0.004 (0.009) | 0.005 (0.011) | 0.006 (0.014) | 0.012 (0.019) |

Findings:
1. **The field localizer (PnP + transforms) matches the ROS localizer on the same pixels**: range differs by < 1 mm
   median, the tag position relative to the vehicle by ~5 mm, and both have the same error vs ground truth.
2. **Bug found (SITL only): the app's Gazebo camera adapter stamped down-camera images 15-33 ms late** (bimodal, with
   some frames 32 ms early): image time was receipt time minus (latest /clock - stamp), and the /clock sample was stale
   for the large 1.6 MP frames. Fixed in field/himat_field/gz_camera.py (d13688a): image time = sim stamp + sliding
   minimum of (receipt - sim) over 5 s of /clock. The Pi does not use this code (it uses the camera driver
   timestamps), but the Pi timestamps still need the bench check in the project notes file "Timestamps".
3. The front residual of about -8 ms after the fix is partly the comparison's own mapping (event-stamp offsets
   spread by tens of ms); the large front p90 range difference (32 mm) comes from frames matched to a neighbouring
   frame at 8-11 m range.

# Paired runs after the timestamp fix (n = 15 pairs, seeds 301-315)
Batches fieldapp2_ros_G1 / fieldapp2_app_G1, clean commit d13688a for all 30 runs. Command as above with
`--seeds 301,...,315`. `analysis/field_app_compare.py ... --out results/field_app_sitl/paired_301-315`.
- The ROS run for seed 301 was first flagged dirty: untracked result folders were in the working tree when it
  started; no tracked file had changed. It was rerun clean (batch fieldapp2_ros_G1_rerun301) and replaced in
  batch.csv (the original is kept as batch_with_dirty_s0301.csv).
- **Repeatability note:** the two runs of ROS seed 301 landed 0.086 m and 0.147 m from the tag. That is a 6 cm
  same-seed spread, larger than the "few cm" stated in the other READMEs. Differences per pair should be read
  with that in mind.

| | ROS | field app |
|---|---|---|
| completed | 15/15 | 15/15 |
| success <= 0.10 m | 14/15 | 15/15 |
| success <= 0.30 m | 15/15 | 15/15 |
| touchdown err median / p90 [m] | 0.044 / 0.074 | 0.038 / 0.069 |
| err at h_land median [m] | 0.031 | 0.023 |
| LAND-segment drift median [m] | 0.017 | 0.018 |
| time to land from CORE, median [s] | 24.4 | 24.7 |
| CORE -> ALIGN, median [s] | 6.00 | 6.04 |

- State path identical in 15/15 pairs.
- Paired app - ROS touchdown error: median -0.006 m, app worse in 6/15 pairs. Wilcoxon p 0.44; sign test p 0.61.

**Conclusion: the ~4 cm gap is not real for the current code.** After the timestamp fix the field app lands like the
ROS controller in SITL: same states, same timing, and no detectable difference in touchdown error at n = 15. The
earlier gap appeared together with the SITL-only timestamp bug. Those 5 pairs differ from the new ones in both
the fix and the run-to-run variation, so attributing the old gap fully to the bug is likely but not proven.
