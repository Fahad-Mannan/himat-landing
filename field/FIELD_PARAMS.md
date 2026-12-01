# Drone parameters for the HiMAT field flights (2026-11-29: proposed, then APPLIED by Fahad)

Source: Fahad's full backup `data/params/pixhawk6x_backup_2026-11-29_full.param` (1082/1082 parameters, read over
TELEM2; git-ignored). Fahad applies the changes himself in
Mission Planner.

Regenerate this comparison with:
```
python field/tools/param_diff.py --backup data/params/pixhawk6x_backup_2026-11-29_full.param \
    --proposal field/field_params_proposal.csv
```
Names, values and behaviour were checked against the Copter-4.6.3 source in ~/ardupilot.

## Link (measured by Fahad, bench)
- Pi /dev/ttyAMA0 (PL011, Bluetooth disabled) to TELEM2: Pi TX -> pin 10, RX -> pin 8, GND -> pin 9, 5 V not connected.
  TELEM2 = SERIAL2 (Pixhawk 6X SERIAL_ORDER).
- Heartbeat: system 13, component 1, type 2 (quadrotor), autopilot 3 (ArduPilot). SYSID_THISMAV = 13.
- The app takes the target ids from this heartbeat and never assumes 1. It sends as system 245, component 191
  (onboard computer), distinct from the GCS (SYSID_MYGCS 255) and from the vehicle. App default
  `--mav /dev/ttyAMA0,115200`.

## APPLIED by Fahad 2026-11-29 15:40 (Mission Planner, props off, verified after Refresh Params)
New file: `data/params/pixhawk6x_himat_field_2026-11-29.param`; baseline: `pixhawk6x_backup_2026-11-29_full.param`.
Check (field/tools/param_diff.py --new ... --intended ...): 52 parameters differ:
- **10 intended changes, all present:**

| parameter | old | new | why |
|---|---|---|---|
| FLTMODE_CH | 0 | **9** | mode switch on CH9 = SwC (the FS-i6X's only 3-position switch; my proposal said CH5) |
| FLTMODE1 / 2 / 3 | 0 / 0 / 23 | **5 / 5 / 5** | Loiter (SwC up) |
| FLTMODE4 / 5 | 23 / 9 | **4 / 4** | Guided (SwC middle) |
| FLTMODE6 | 9 | 9 (unchanged) | Land (SwC down) |
| RC9_OPTION | 70 (AltHold) | **0** | CH9 is now the mode switch |
| PLND_ENABLED | 1 | **0** | HiMAT flights match SITL (PLND off) |
| SR2_POSITION | 0 | **25** | LOCAL_POSITION_NED + GLOBAL_POSITION_INT to the Pi |
| SR2_EXTRA1 | 0 | **25** | ATTITUDE (+ AHRS2; GCS_PID_MASK 0, so no PID_TUNING) to the Pi |

- **7 SR1_* (TELEM1, the 433 MHz radio), ACCEPTED as expected (Fahad 2026-11-29):** SR1_EXTRA1 0 -> 4, SR1_EXTRA2
  0 -> 4, SR1_EXTRA3 0 -> 2, SR1_EXT_STAT 0 -> 2, SR1_POSITION 0 -> 2, SR1_RAW_SENS 0 -> 2, SR1_RC_CHAN 0 -> 2.
  - These are Mission Planner's default telemetry rates for TELEM1, saved when it connected (most likely over the
    433 MHz radio). Kept as they are.
  - They do not touch the Pi link (SR2) and are harmless for the app.
  - Future diffs against pixhawk6x_himat_field_2026-11-29.param already contain them.
- **16 automatic:** BARO1/2_GND_PRESS and INS_GYR*OFFS / *_CALTEMP are saved by the boot calibrations; STAT_BOOTCNT
  and STAT_RUNTIME are counters.
- **19 hidden:** all PLND_* sub-parameters. PLND_ENABLED has AP_PARAM_FLAG_ENABLE, so ArduPilot hides the group while it
  is 0. The values stay stored (1082 -> 1063 listed) and reappear when it is set back to 1 (PLND baseline flights).

## Switches and flight procedure (bench-tested by Fahad with the transmitter on)

| switch | channel | function | positions |
|---|---|---|---|
| SwC | CH9 (FLTMODE_CH 9) | flight mode | up = **Loiter**, middle = **Guided**, down = **Land** |
| SwB | CH8 (RC8_OPTION 56) | Loiter | up = no change, down = **Loiter** |
| SwD | CH10 (RC10_OPTION 4) | RTL | up = no change, down = **RTL** |
| (CH7) | RC7_OPTION 153 | arm / disarm | unchanged |

- No AltHold or Stabilize switch any more (RC9_OPTION freed).
- Releasing SwB or SwD returns to the SwC mode (Copter-4.6.3 `do_aux_function_change_mode`). If SwC is at Guided,
  that is Guided again. The app stays latched in OVERRIDE, sends nothing, and the vehicle holds (GUID_TIMEOUT 3 s).
- Procedure:
  1. Arm and take off in Loiter (SwC up).
  2. Hover at 4 m about 7 m before the guidance tag.
  3. Move SwC to the middle (Guided) to hand control to the app.
- During autonomous runs: SwC middle, SwB up, SwD up.
- **Abort:** SwC up (Loiter), or SwB down (Loiter). SwD down (RTL) and SwC down (Land) also stop the app.

## Checked, no change needed

| parameter | value | note |
|---|---|---|
| SERIAL2_PROTOCOL / SERIAL2_BAUD | 2 / 115 | MAVLink2, 115200 (kept: the MQTT setup uses it) |
| BRD_SER2_RTSCTS | 2 (auto) | the link works with TX/RX/GND only. If messages drop under load, set 0 |
| SYSID_THISMAV / SYSID_MYGCS / SYSID_ENFORCE | 13 / 255 / 0 | companion commands from system 245 are accepted |
| FLTMODE_GCSBLOCK | 0 | the app may request LAND over MAVLink |
| GUID_TIMEOUT / GUID_OPTIONS | 3 / 0 | vehicle stops 3 s after the last app setpoint |
| AHRS_EKF_TYPE, EK3_SRC1_POSXY / VELXY / POSZ / VELZ / YAW | 3, 3 / 3 / 1 / 3 / 1 | EKF3, GPS + baro + compass |
| RNGFND1_TYPE | 0 | no rangefinder, as in SITL |
| LAND_SPEED / LAND_SPEED_HIGH / LAND_ALT_LOW / LAND_REPOSITION | 50 / 0 / 1000 / 1 | 0.5 m/s final descent, as in SITL. Pilot repositioning in LAND is allowed |
| WPNAV_SPEED / _UP / _DN | 1000 / 250 / 150 | not used by GUIDED velocity commands (app max 1.75 m/s) |
| FENCE_ENABLE / TYPE / RADIUS / ALT_MAX / ALT_MIN / ACTION / MARGIN | 1 / 7 / 250 / 40 / -10 / 1 / 2 | fence on: alt + circle + polygon (no polygon loaded, FENCE_TOTAL 0). Breach: RTL or Land |
| FS_THR_ENABLE / FS_THR_VALUE | 1 / 975 | RC loss: RTL, also from Guided (FS_OPTIONS bit 2 not set) |
| FS_OPTIONS | 16 | bit 4: continue in pilot-controlled modes on GCS failsafe |
| FS_GCS_ENABLE / FS_GCS_TIMEOUT | 0 / 5 | GCS failsafe off (the app is not a GCS) |
| FS_EKF_ACTION / FS_EKF_THRESH / FS_EKF_FILT | 1 / 0.8 / 5 | EKF failsafe: Land |
| FS_VIBE_ENABLE / FS_CRASH_CHECK / FS_DR_ENABLE / FS_DR_TIMEOUT | 1 / 1 / 2 / 30 | |
| BATT_FS_LOW_ACT / BATT_FS_CRT_ACT | 1 / 1 | Land. Low 14.0 V / 660 mAh, critical 13.6 V / 330 mAh |
| RTL_ALT | 1500 | 15 m |
| ARMING_CHECK / LOG_BITMASK | 1 / 180222 | all pre-arm checks; logging on |

## Later (not needed for tomorrow's GPS flights)

| parameter | current | proposed | when |
|---|---|---|---|
| SR2_EXT_STAT | 0 | 2 | if the app should log SYS_STATUS / GPS_RAW_INT |
| PLND_ENABLED, then PLND_CAM_POS_X / Y / Z | 0, then 0 / 0 / 0 (hidden while disabled) | 1, then -0.02 / -0.02 / 0.17 | PLND baseline flights (measured down camera, FRD). These also need a LANDING_TARGET sender on the Pi, not built yet. Set PLND_ENABLED back to 0 for HiMAT flights |
| LOG_DISARMED | 0 | 1 | 30-min static GPS log for tau, then back to 0 |
| VISO_TYPE 1, VISO_DELAY_MS (measured), VISO_POS_M_NSE 0.10, EK3_SRC2_POSXY 6 / VELXY 0 / POSZ 1 / VELZ 0 / YAW 1 | | | GPS-free flights (phase c), only after stable tag-based hover with GPS |
| RCx_OPTION 90 | | | GPS-free flights: EKF source-set switch on a spare channel |
| ARMING_CHECK | | exclude bit 18 only | GPS-free flights. The app also needs the vision-position sender wired in |

## Stream-rate fallback in the app
The SR2 parameters are the primary path. If LOCAL_POSITION_NED / ATTITUDE do not arrive within 3 s of the first
heartbeat, the app requests them for this link with MAV_CMD_SET_MESSAGE_INTERVAL (25 Hz pose and attitude, 2 Hz
GLOBAL_POSITION_INT):
- This is not a parameter change. It lasts until reboot and applies to TELEM2 only.
- It is logged as `stream_request` in events.jsonl.
- `--stream-request never` disables it.
- It is the only message OBSERVE mode can send.

## Sim vs field differences (2026-11-29; the sim and every SITL batch keep the sim values)

| item | sim / SITL batches | field (Pi folder field/pad/field_design and app defaults) | source |
|---|---|---|---|
| front camera mount (base_link FLU) | (+0.20, 0, -0.075) m, tilt 49.0 deg | **(+0.18, 0, -0.095) m**, tilt 49.0 deg | bench (Fahad), remount |
| landing tag ID 1 black edge | 0.169 m | **0.178 m** (tape, outer edge of the black square) | bench (Fahad); guidance 0.750 m and centre spacing 0.65 m confirmed |
| AprilTag decimate / threads | 1 / 4 per camera (sim apriltag_ros; SITL field-app tests used the stated values) | **2 / 2** per camera, refine_edges on | Pi 4 bench: decimate 1 too slow (front 8 Hz) |
| detector rate | 15 Hz both cameras (render profile `campaign`) | **capped at 15 Hz**: measured front 14.96 Hz, down 14.93 Hz; uncapped front 18.6 Hz, down 15.2 Hz | Pi 4 bench, both cameras running |
| detection latency (sensor -> result, p50) | ROS apriltag latency ~25 ms median (down 25, front 26 ms; FD_main_G2 n = 180, C_ref_gps_G1 n = 40) | **front 73-74 ms, down 114-128 ms** | Pi 4 bench |
| camera model | equivalent pinhole with the true edge angles, D = 0 (Gazebo ogre2 has no distortion) | real lens K, D (calibration) in PnP | results/certified_nominal_calibrated |
| images | ideal (no blur, noise, exposure limits) | real | - |
| EKF local z on the ground | ~0 (SITL EKF origin at the take-off point) | **+7.1 / +10.2 m at arming, drifting** (baro vs EKF origin); app uses z above the ground reference (fix-z-ground) | field 2026-11-30 (.BIN, F02/F03) |

**Read-only certificate with the field values** (49.0 deg, h_app 4 m, R_start 7 m; analysis/certify_nominal.evaluate
with s_landing 0.178 and the remounted front camera). Still feasible:

| | m_full nominal | m_full at mount - 3 | theta_max slack | feasible mount at R 7 m |
|---|---|---|---|---|
| sim nominal (0.169 m, front 0.20/-0.075) | +0.468 m | +0.239 m | 2.19 deg | 48.55-51.15 deg |
| field (0.178 m, front 0.18/-0.095) | +0.489 m | +0.262 m | 2.00 deg | 48.25-51.0 deg |

**Minimum full-tag height and the h_land margin for 0.178 m:**
- With zero lateral error and +/- 5 deg tag yaw, the whole tag fits the short axis (16.32 deg) at camera height
  >= 0.329 m, i.e. base_link >= 0.507 m. For 0.169 m: 0.313 m / 0.491 m.
- With the error budget (analysis/h_land_budget.py with s = 0.178; per-axis error, lever arm, attitude; same G1/G2
  DESCEND ground-truth samples):

  | | G1 required h_land (p95) | full tag in view at h_land 0.8 m | G2 required h_land (p95) | full tag in view at 0.8 m |
  |---|---|---|---|---|
  | 0.169 m | 0.761 m | 97.6 % | 0.923 m | 86.9 % |
  | 0.178 m | 0.778 m | 96.6 % | 0.939 m | 84.4 % |

  h_land 0.8 m still covers the G1 p95 for the field tag, with 2 cm margin. With tracked descent the app keeps
  descending below 0.8 m anyway and loses the full tag at about base_link 0.51 m (blind from there to the 0.30 m
  hand-over, about 0.4 s at 0.5 m/s).

**Latency (field 73-128 ms vs sim ~25 ms): does it matter?** Mostly no, by construction; the residual risk is the
timestamp itself.
- Every observation carries the IMAGE time (driver SensorTimestamp / V4L2 timestamp). The vehicle pose is
  interpolated at that time (pose buffer 2 s), and the motion since the image is added back (`_rel_landing`:
  last_veh - pos). So a longer latency does not shift the tag position; it only arrives later.
- Freshness and timers use image time: t_fresh 0.5 s >> 0.13 s, so no false "lost" states. The tracked-descent tag
  height (last sighting minus commanded descent since the image) and the 2 s blind timer are both counted from the
  image time.
- Control delay: the horizontal loop (kp 0.8 1/s) gains about 0.1 s of dead time, roughly 5 deg of phase at its
  bandwidth. That is small, and the approach / descent speeds are 0.3-1.75 m/s with a slew limit.
- What would matter is a WRONG image timestamp. The SITL camera-adapter bug (15-33 ms late) cost about 3-4 cm in the
  first field-app test. On the Pi the sensor timestamps are used; their clock is checked against MONOTONIC/BOOTTIME
  in the app, and bench_detect reports the latency clock.
- Not yet tested: the controller in SITL with the field latency. An injected 75 / 120 ms delay in the SITL camera path
  would settle it, as an optional overnight check.

## Field code from 2026-11-30 afternoon: branch fix-z-ground (post-hoc safety fix, Fahad's decision)
Found in today's field logs (F02, F03, dataflash 2026-11-30_12-47-14): LOCAL_POSITION_NED z on the ground was +7.1 m at
the first arm and +10.2 m at the second (EKF origin vs baro; Mission Planner's home-relative altitude reads 0 after
arming, the EKF-origin z does not). With main 3d2b1a9 the app's h_app gates were already satisfied on the ground and
SEARCH (before the first tag) aimed 7-10 m below the vehicle.
- Fix (code commit c32ec13): ground reference z_ground = last LOCAL z while disarmed, frozen at arming; gates use the
  height above it; the pilot hand-over also needs the guidance tag in the front view (last 0.5 s); the default tag
  plane before the first sighting is z_ground - rest height. DESCEND, h_land, tracked descent and the touchdown guard
  were already offset-proof (tag heights / same-frame differences) and are unchanged.
- SITL: identical at offset 0; with an injected 10.2 m offset the app flies the full path and lands (results/z_offset_sitl).
- Procedure: start the app BEFORE arming, a new run (new RUN name) for every flight. The console prints
  "ground reference ... frozen at arming" at arming; GCS/console "HiMAT waiting: alt low" until 3.8 m above the
  ground reference, "guidance tag not in view" if ID 0 is not seen, then "HiMAT ready: SwC to Guided".
- Also seen: in flight the EKF height above its ground value differed from the tag-derived height by -0.4 to +3.0 m
  (F02) and +0.3 to +1.65 m (F03), largest in the down-camera segments; the tag heights agree between cameras and with
  the pilot's by-eye heights. The app's landing decisions use the tag heights.

## Camera orientation check (Fahad, night 2026-11-29/30, recorded 2026-11-30 01:24; label bench)
- **Down camera B0445 was mounted 90 deg off:** nose at the image TOP. tag_check read ID 1's top edge at -2 deg, against
  +90 expected.
  - With the camera as it was, the certificate fails: m_full -0.093 m nominal and -0.320 m at mount - 3 (field values).
    The short image axis (half-angle 16.32 deg) was along travel instead of the long one (23.98 deg).
  - The app's down-camera rotation was also 90 deg off, so landing-tag positions would have come out rotated.
- **Fix:** the camera was rotated 90 deg about its own centre, so nose = image RIGHT as designed (config, sim,
  certificate and cameras.yaml: image right = body +x, image down = body -y).
  - Lens untouched, so the calibration stays valid.
  - Position unchanged: (-0.02, +0.02, -0.17) m from the Pixhawk centre.
  - No config change.
- **Re-check** (bench_detect + field/tools/tag_check.py; drone level about 1.1 m over ID 1, nose towards ID 0):
  - ID 1 top-edge rotation **+89 deg -> OK** (expected +90; SITL reference +97 with the random start yaw);
  - detected in 100 % of frames at 14.7 Hz, decision margin 147;
  - PnP range 1.16 m, consistent with the ~1.1 m hover height.
- **Front camera B0495:** the USB was unplugged during the work and reconnected to the same port. The
  /dev/v4l/by-id path was found, 15.0 Hz, no errors. Front mount (+0.18, 0, -0.095) m and tilt 49.0 deg unchanged.
- **Before every field session:** repeat the orientation check for both cameras (field/BENCH_RANGE_TEST.md section 3).
  Expected top-edge rotation: down about +90 deg, front about 0 deg, each within +/- 30 deg.

## Hardware note: front camera remounted (Fahad, 2026-11-29, label bench)
- Front camera B0495 remounted to about **(+0.18, 0, -0.095) m** in base_link FLU (was +0.20, 0, -0.075 m).
- Tilt is still 49.0 deg; the lens is untouched (calibration still valid). No drone parameter is affected.
- Propagated to the Pi's field folder only (field/pad/field_design/cameras.yaml, 2026-11-29). sim/config/default.yaml and
  all SITL batches keep (+0.20, 0, -0.075).
- Read-only certificate check with the new lever arm (analysis/certify_nominal.evaluate, 49.0 deg, h_app 4 m, R_start
  7 m), still feasible:

  | | m_full nominal | m_full at mount - 3 | theta_max slack | acquisition px / view | feasible mount at R 7 m |
  |---|---|---|---|---|---|
  | old mount | +0.468 m | +0.239 m | 2.19 deg | 49.5 px / 60.0 deg | 48.55-51.15 deg |
  | remount | +0.494 m | +0.266 m | 2.00 deg | 49.4 px / 60.2 deg | 48.15-51.0 deg |

  The remount moves the lower tilt bound down by 0.4 deg, so 49.0 deg now has 0.85 deg of margin on the low side.
- In the field app, the front camera's extrinsics in field/pad/field_design/cameras.yaml are 2 cm off in x and z.
  The guidance tag is localized relative to the camera, so its estimated position shifts by about 2-3 cm.

## Pi side (already done by Fahad 2026-11-29)
PL011 UART on GPIO 14/15 as /dev/ttyAMA0, Bluetooth disabled, serial console off.
