# HiMAT field-app runbook (Raspberry Pi 4 + Pixhawk 6X)

Status 2026-11-29: written on the OMEN; nothing here has been run on the Pi or the Pixhawk. Every step that
touches the drone needs Fahad's approval in the session and the parameter backup
`pixhawk6x_mqtt_flights_2026-11.params` (rules in the project notes file). Label all data from these flights `field`.

The app has three modes:

| mode | flags | what it sends to the Pixhawk |
|---|---|---|
| OBSERVE (default) | none | nothing; reads MAVLink, detects, localizes, runs the controller core and logs it |
| COMMAND, pilot take-off | `--allow-commands --pilot-takeoff` | only GUIDED velocity + yaw setpoints after the pilot switches to GUIDED at h_app; LAND at h_land |
| COMMAND, SITL | `--allow-commands --sitl` | arms and takes off by itself: SITL only; refused on the Pi |

Pilot override (command mode): any flight mode the app did not request (pilot switch, failsafe) makes the app
stop sending for the rest of that run (phase OVERRIDE, logged). Switching back to GUIDED does NOT give control
back to the app; start a new run for a new attempt. If the app or the Pi dies in GUIDED, ArduPilot stops the
vehicle after ~3 s without a new velocity setpoint and holds; the pilot then switches to Loiter.

## Switches (applied and bench-tested by Fahad 2026-11-29; field/FIELD_PARAMS.md)

| switch | channel | up | middle | down |
|---|---|---|---|---|
| **SwC** (flight mode) | CH9, FLTMODE_CH 9 | **Loiter** | **Guided** (hand-over to the app) | **Land** |
| **SwB** | CH8, RC8_OPTION 56 | no change | - | **Loiter** |
| **SwD** | CH10, RC10_OPTION 4 | no change | - | **RTL** |

- Arm/disarm is on CH7 (RC7_OPTION 153). There is no AltHold or Stabilize switch any more.
- Releasing SwB or SwD returns to the SwC mode. If SwC is at Guided, that is Guided again, but the app stays latched in
  OVERRIDE and sends nothing; the vehicle holds (GUID_TIMEOUT 3 s).
- During autonomous runs: **SwC middle, SwB up, SwD up.**

## 0. Before the field day (OMEN)
1. Parameters: done 2026-11-29. Fahad applied the 10 changes (SwC CH9 Loiter / Guided / Land, RC9_OPTION 0,
   PLND_ENABLED 0, SR2_POSITION / SR2_EXTRA1 25) and verified the switches on the bench.
   - Field file: data/params/pixhawk6x_himat_field_2026-11-29.param.
   - Before flying, check that the vehicle still matches it: Refresh Params, save, then
     `python field/tools/param_diff.py --backup data/params/pixhawk6x_himat_field_2026-11-29.param --new <today>.param`.
     Expected: only automatic differences (STAT_*, BARO*_GND_PRESS, INS_GYR*).
2. Calibrations: done 2026-11-29 (sim/config/calib/down_b0445_1456x1088.yaml, front_b0495_960x600.yaml; 960x600 is
   binned). The world generator writes them into cameras.yaml `real_lens`, and the app loads them from there on the Pi.
   Re-certified design: mount tilt 49.0 deg, h_app 4.0 m, start 7.0 m from the guidance tag
   (results/certified_nominal_calibrated).
3. Bench detection rate on the Pi measured (field/tools/bench_detect.py).
4. Unit tests pass: `python -m pytest -q field/test`.

## 1. At the site: lay out the pad, then make the field world folder (OMEN or Pi)
1. Pad: guidance tag ID 0 beyond the landing tag ID 1 along the approach line, centre spacing as measured
   (nominal 0.65 m), tag tops pointing along the direction of travel. Weigh the sheets down; flat ground.
2. Measure and write on the data sheet (field/FIELD_DATASHEET.md): centre spacing, front-camera mount tilt
   (inclinometer on the camera plate), approach bearing (TRUE compass bearing of travel, start -> pad).
3. Set the approach bearing in the field world folder (field/pad/field_design/README.md):
   ```
   python3 ~/himat/field/tools/set_heading.py --layout ~/himat/field/pad/field_design/layout.yaml --bearing <TRUE deg>
   ```
   If the measured tilt or spacing differs from 49.0 deg / 0.65 m, regenerate on the OMEN instead (command in that
   README) and re-check the certificate. The approach direction in layout.yaml drives SEARCH and BACKOFF, so a wrong
   bearing sends the search the wrong way.
4. Copy the code to the Pi (the app imports the controller core from src/):
   ```
   cd ~/himat && rsync -av --relative --exclude __pycache__ field src/himat_control src/himat_perception \
       <user>@<pi-host>:~/himat/
   ```
   `--relative` keeps the repo layout on the Pi (~/himat/field, including field/pad, and ~/himat/src/...).

## 2. Pi checks (drone powered, props OFF, no arming)
1. `rpicam-hello --list-cameras` shows imx296.
   - `ls -l /dev/v4l/by-id/` shows the B0495 as `...-video-index0`. Its /dev/videoN number can change on reboot;
     the app and tools open the stable by-id path (`--front-device auto`, or pass the path).
   - `v4l2-ctl -d /dev/v4l/by-id/<name>-video-index0 --list-formats-ext` lists 960x600 YUYV.
2. Pixhawk link: Pi /dev/ttyAMA0 to TELEM2 at 115200. This is the app default `--mav /dev/ttyAMA0,115200` (link
   verified by Fahad 2026-11-29: heartbeat system 13, component 1). The app reads the vehicle ids from the heartbeat
   (`fcu` event in events.jsonl) and sends as system 245, component 191. If SR2_POSITION / SR2_EXTRA1 are not set yet,
   it requests the streams itself (`stream_request` event; `--stream-request never` disables that). Check with a 20 s OBSERVE run (step 3): `events.jsonl` must not contain
   `no_fcu`; `state.csv` stays empty until the vehicle is at h_app (expected on the ground).

## 3. Field phase (a): OBSERVE flights (manual flight, the app sends nothing)
Start on the Pi before take-off (one run per flight; the run folder name goes on the data sheet):
```
source ~/himat-venv/bin/activate
python3 ~/himat/field/himat_field/app.py --mav /dev/ttyAMA0,115200 --source pi \
    --world-dir ~/himat/field/pad/field_design \
    --config ~/himat/src/himat_control/config/hard_switch.yaml --threads 2 --max-s 900 \
    --out ~/himat_runs/<date>_F<nn>_observe
```
Calibrations come from cameras.yaml real_lens, and the app refuses to start on the Pi without them. `app_start` in
events.jsonl logs the calibration source and the front device path.
Fly in Loiter (SwC up; SwC never at Guided in OBSERVE runs): take off, climb to h_app (4.0 m), position 7.0 m before
the guidance tag on the approach line,
nose along the approach, and fly slowly over the pad at 4 m, then descend over the landing tag to ~1 m. The app
starts its controller core at h_app and logs what it would command. Stop with Ctrl-C after landing.

## 4. Field phase (b): COMMAND flights with GPS (only after approval in the session)
Same command plus `--allow-commands --pilot-takeoff` and a new `--out` (`..._F<nn>_cmd`).
0. Before arming: SwC up (Loiter), SwB up, SwD up. Start the app; the `fcu` event shows system 13, and
   `streams_ok` shows that SR2 delivers.
1. Pilot arms and takes off in Loiter (SwC up), climbs to 4.0 m, and hovers about 7.0 m before the guidance tag on the
   approach line (within about +/-0.5 m), nose along the approach.
2. Pilot moves SwC to the middle (Guided): hand-over. The app starts (phase CORE, `handover: pilot`) only if armed, in
   GUIDED and at >= 0.95 x h_app (3.8 m). If SwC goes to Guided lower down, the app waits.
3. The app approaches, hands over between tags, aligns and descends at 0.3 m/s to h_land 0.8 m, then requests LAND
   itself (SwC can stay in the middle).
4. After disarm the app ends (phase DONE). Measure the touchdown error by tape BEFORE moving the drone
   (landing-tag centre to the point under the vehicle centre; data sheet).

### Abort (any time)
- **SwC up (Loiter)**, or **SwB down (Loiter)**. The app latches OVERRIDE and sends nothing more in this run.
- SwC down (Land) and SwD down (RTL, climbs to RTL_ALT 15 m) also take over. A failsafe mode change (battery Land,
  EKF Land, RC-loss RTL) latches OVERRIDE the same way.
- After an abort, take the next attempt in a new run: Ctrl-C, then start the app with a new `--out`.
- If in doubt about the link or the Pi: same; the app is never needed to stop the vehicle.
- Ctrl-C on the Pi stops the app; in Guided the vehicle then holds after ~3 s: SwC up.
- The RC transmitter and the 433 MHz GCS link stay the primary safety path; the app does not change failsafes.

## 5. Logs to keep per flight
- App folder `~/himat_runs/<run>/`: meta.json, events.jsonl, obs.csv, state.csv.
- Pixhawk dataflash log (.bin) of the flight (download in Mission Planner after the session).
- The filled data-sheet row (FIELD_DATASHEET.md / field_datasheet.csv), a phone video of the landing, and a
  photo of the tape measurement.
- After the session: copy `~/himat_runs/` to the OMEN `~/himat/data/field/<date>/` (git-ignored), then run
  `analysis/process_field_runs.py` (section 6).

## 6. After the session (OMEN)
```
python analysis/process_field_runs.py --runs data/field/<date> --datasheet data/field/<date>/field_datasheet.csv \
    --out results/field_<date>
```
Writes field_runs.csv (same metric names as the SITL batch.csv where they exist) and a README stub with n.
Run kinds: `observe_carried` (never above 1 m: the hand-carried observe run), `observe_flight` (manual flights: shakedown
hover, perception passes), `command` (--allow-commands; tracked descent exit reason and LAND height are listed).
Touchdown error = hypot(touchdown_fwd_cm, touchdown_right_cm) from the sheet (tape from the landing-tag centre to the
point under the Pixhawk centre; + = beyond the tag / right of travel); touchdown_err_cm, if also taped, is cross-checked.

Perception passes and the front range check (same session folder; .BIN files optional, for the barometer):
```
python analysis/field_passes.py --runs data/field/<date> --bin data/field/<date>/bin/*.BIN --out results/field_<date>/passes
```
- passes.csv, one row per pass (pass_index 1 = first; re-approaches after a back-off are 2+): last front ID 0 and first
  down ID 1 detection times, along-track positions (from the tags, drift-free), heights (tag, EKF, baro), theta_eff,
  heading and lateral offset, the observed overlap (> 0) or gap (< 0) in m and s, and the predictions at the height
  actually flown: certificate m_full(h, theta_eff) and the tag-corner projection with the attitudes at both endpoints.
  Command runs give the same from their APPROACH (controller_state column).
- hover.csv: windows >= 5 s with ID 0 in the front view and the vehicle nearly still (the hover at the start point):
  detection rate and ESTIMATED fraction (rate / 15 Hz cap), longest gap, range, decision margin, pixel size.
- The world folder is taken from meta.json; logs copied from the Pi fall back to field/pad/<folder name> in the repo,
  or pass --world-dir.
- Validated on SITL against ground truth: results/field_passes_validation/README.md.

Figures and the per-run table (touchdown scatter with 0.10 / 0.30 m circles, run table, overlap vs height with the
certificate; field folder values for the certificate curve):
```
python analysis/field_figures.py --runs results/field_<date>/field_runs.csv --passes results/field_<date>/passes/passes.csv --out results/field_<date>/figures
# log-based touchdown estimate (+ flight map from the .bin), per-run report, autopilot dynamics, front-rate bins:
python analysis/field_touchdown_estimate.py --runs data/field/<date> --bin data/field/<date>/bin/*.bin --runs-csv results/field_<date>/field_runs.csv --out results/field_<date>/touchdown_estimate
python analysis/field_run_report.py --runs data/field/<date> --field-dir results/field_<date>
python analysis/field_flight_dynamics.py --runs data/field/<date> --bin-dir data/field/<date>/bin --estimate results/field_<date>/touchdown_estimate/touchdown_estimate.csv --out results/field_<date>/flight_dynamics.csv
python analysis/field_front_rate_bins.py --runs data/field/<date> --out results/field_<date>/front_rate_bins.csv
# full example with every option: results/field_2026-11-30/README.md
```
(Tested on the SITL field-app runs: results/field_passes_validation/figures_sitl_test.) Expect the observed overlap to be
  LARGER than the full-tag prediction: in SITL the detector kept the guidance tag with a corner up to ~28 px outside the
  image.
