# VIBE aggregates from the MQTT flights and a proposed vibration model (label `field`; proposal only)

Source: `scripts/analysis/vibe_aggregate.py` over the five MQTT-flight logs in `data/mqtt_logs/` (git-ignored,
never published). Only VIBE (IMU 0) and BARO records are read; output is aggregates only
(`vibe_aggregate.json`, flight labels without dates or times). Airborne = BARO altitude > 1.5 m above the
first sample. n = 18 294 VIBE samples airborne, five flights, ~1 830 s airborne.

VIBE.VibeX/Y/Z is ArduPilot's vibration metric: the standard deviation of the primary accelerometer after a
~5 Hz high-pass, in m/s^2. Clip = accelerometer clipping count.

| axis | median | p95 | max | per-flight medians |
|---|---|---|---|---|
| X | 16.9 | 23.3 | 63.2 | 12.0-18.7 |
| Y | 29.5 | 46.2 | 70.5 | 22.5-37.4 |
| Z | 25.0 | 43.8 | 73.4 | 20.7-30.8 |

Clipping: 1 event in total (F2), 0 in the other flights.

Reading: by ArduPilot's guidance, under 30 m/s^2 is normally acceptable and over 60 is a problem. On this
drone Y and Z run at about 25-30 m/s^2 median with p95 around 45, so the vibration is high but not yet
clipping. This matters for the field campaign: tag-based hover and EKF quality. No action on the drone
without approval and the parameter backup.

## Proposed vibration model (NOT used in any run yet; needs Fahad's approval)

The sim currently has the IMU sensor floor only: Gazebo white noise of 1.48 mrad/s and 0.0153 m/s^2, which
is about 1000 times below the field VIBE level.

1. Mechanism: ArduPilot SITL's own motor-synchronous vibration model, so the frequency follows motor speed.
   - `SIM_VIB_MOT_MAX` (Hz at full throttle), `SIM_VIB_MOT_MULT`, `SIM_VIB_MOT_HMNC` (harmonics), with
     amplitude set by `SIM_ACC1_RND`.
   - `AP_InertialSensor_SITL` adds `sin(phase) * noise(ACC1_RND * VIB_MOT_MULT)` per axis while the motors
     run.
   - This passes through the same INS filters as on the drone (INS_ACCEL_FILTER, harmonic notch if
     enabled).
2. Calibration target: per-axis VIBE in a SITL hover equal to the field medians (X 17, Y 30, Z 25 m/s^2),
   with the p95 reported alongside. SITL logs VIBE itself, so compare like with like.
   - One amplitude parameter serves all axes. The per-axis ratio X:Y:Z of about 0.6:1:0.85 can't be set
     per axis with VIB_MOT, so match the Y median and report the X and Z mismatch.
   - Alternative: SIM_VIB_FREQ_X/Y/Z, a fixed frequency per axis, which also cannot set a per-axis
     amplitude.
3. The frequency is not observable from VIBE alone.
   - Rough estimate: 920 KV × 14.8 V × hover throttle (unknown) / 60 gives about 100-130 Hz rotation,
     so about 200-260 Hz blade-pass for 2-blade props.
   - A measured spectrum needs the IMU batch sampler (INS_LOG_BAT_*), which is a real-drone parameter
     change (backup + approval rules), or the existing logs' FFT records if any exist. They were not
     read: only VIBE and BARO are approved.
4. Use: a separate "vibration" condition in the stress grid (on/off), not the nominal, until the frequency
   is measured.
