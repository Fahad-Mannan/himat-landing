# Copy to the Pi (from the dev worktree ~/himat-dev, branch dev-2026-11-27)

## ONE command for everything the Pi needs (2026-11-30 ~00:20; supersedes the per-section lists below)
Overwrites the Pi's field_design/layout.yaml: no bearing is set yet; set it at the site with set_heading.py.
Verified on the OMEN: the same tar unpacked into an empty directory runs app.py --help, the Pi argument defaults
(decimate 2, 2 threads, 15 Hz, /dev/ttyAMA0,115200), tag_check.py and set_heading.py with the system Python.
```
cd ~/himat-dev && PI=<user>@<pi-host> && tar czf - \
  field/himat_field/__init__.py field/himat_field/app.py field/himat_field/mav.py field/himat_field/cameras.py \
  field/himat_field/localizer.py field/himat_field/apriltag_detect.py field/himat_field/frames.py field/himat_field/charuco.py \
  field/tools/bench_detect.py field/tools/capture_calib.py field/tools/set_heading.py field/tools/observe_summary.py \
  field/tools/tag_check.py \
  field/pad/field_design/layout.yaml field/pad/field_design/cameras.yaml field/pad/field_design/manifest.yaml \
  field/pad/field_design/README.md \
  field/FIELD_RUNBOOK.md field/FIELD_PARAMS.md field/FIELD_DATASHEET.md field/field_datasheet_template.csv \
  field/BENCH_RANGE_TEST.md field/PI_SETUP.md field/PI_SYNC.md \
  src/himat_control/himat_control/__init__.py src/himat_control/himat_control/core.py \
  src/himat_control/himat_control/handoff.py src/himat_control/config/hard_switch.yaml \
  src/himat_control/config/perception_aware.yaml \
  src/himat_perception/himat_perception/__init__.py src/himat_perception/himat_perception/transforms.py \
  | ssh $PI 'mkdir -p ~/himat && tar xzf - -C ~/himat && echo copied'
```
Then on the Pi: the checks in section 4, and the tag check in field/BENCH_RANGE_TEST.md section 3.

---
Earlier per-change lists (kept for reference):

Run on the OMEN; replace `<user>@<pi-host>`. Paths on the Pi mirror the repo (~/himat/...). Nothing here touches the
Pixhawk.

## 1. This change: Pi field folder with the remounted front camera
`cameras.yaml` now has the front camera at (+0.18, 0, -0.095) m, tilt 49.0 deg; `manifest.yaml` is its provenance.
`layout.yaml` is unchanged, so it is NOT copied: a bearing already set on the Pi with set_heading.py is kept. If the Pi
has no field folder yet, copy layout.yaml too (third line).
```
cd ~/himat-dev
scp field/pad/field_design/cameras.yaml field/pad/field_design/manifest.yaml <user>@<pi-host>:~/himat/field/pad/field_design/
# only if the Pi has no field_design folder yet (then set the bearing there with set_heading.py):
# scp field/pad/field_design/layout.yaml field/pad/field_design/README.md <user>@<pi-host>:~/himat/field/pad/field_design/
```

## 2. Camera fix + detector defaults (updated 2026-11-29 22:30, commit 3939d4d)
- cameras.py: stable /dev/v4l/by-id front path; down camera forced to 1456x1088 YUV420 at the full sensor with a
  checked configuration; every frame checked 2-D uint8 (the bench_detect --camera both crash).
- app.py: start-up check, detector defaults decimate 2 / 2 threads / refine on / 15 Hz cap.
- bench_detect.py: exits when a camera process dies; same defaults.
- apriltag_detect.py: unchanged, copy anyway.
```
cd ~/himat-dev
scp field/himat_field/cameras.py field/himat_field/app.py field/himat_field/apriltag_detect.py \
    <user>@<pi-host>:~/himat/field/himat_field/
scp field/tools/bench_detect.py <user>@<pi-host>:~/himat/field/tools/
scp field/BENCH_RANGE_TEST.md <user>@<pi-host>:~/himat/field/
```

## 2b. Down-camera fix, second round (2026-11-29 ~23:00): only cameras.py changed
Root cause of "main stream array (480, 640, 4)": reading Picamera2.sensor_modes after configure() re-configured the
camera to picamera2's 640x480 XBGR8888 preview. Now: exactly one configure(), start() without arguments, sensor_modes
never read.
```
cd ~/himat-dev
scp field/himat_field/cameras.py <user>@<pi-host>:~/himat/field/himat_field/
```
Check on the Pi:
```
cd ~/himat && python3 field/tools/bench_detect.py --camera both --duration 10 --rate-hz 15 --label startup_check
```

## 2c. Detector settings + field folder + observe test (2026-11-29 ~23:45)
- app.py: detector settings only from the command line (decimate 2, 2 threads, refine, 15 Hz), printed at start-up;
  clearer message when the pose is missing.
- field_design/: layout.yaml now carries decimate 2 / 2 threads (no bearing yet: layout.yaml may be overwritten).
- observe_summary.py: new checker for a run folder.
```
cd ~/himat-dev
scp field/himat_field/app.py field/himat_field/cameras.py <user>@<pi-host>:~/himat/field/himat_field/
scp field/pad/field_design/layout.yaml field/pad/field_design/cameras.yaml field/pad/field_design/manifest.yaml \
    field/pad/field_design/README.md <user>@<pi-host>:~/himat/field/pad/field_design/
scp field/tools/observe_summary.py <user>@<pi-host>:~/himat/field/tools/
```

### Observe-mode test tonight (props OFF, Pixhawk on TELEM2, no flight, the app sends nothing)
- LOCAL_POSITION_NED needs an EKF origin, i.e. a GPS 3D fix.
  - Indoors without GPS the app prints "no LOCAL_POSITION_NED ... needs an EKF origin" after 90 s and stops. That
    still verifies the link (heartbeat sys 13, attitude), but not the cameras in the app.
  - Put the drone where it gets a fix (window / doorway / outdoors), or check the cameras with bench_detect instead.
- `--stream-request never` makes the run strictly receive-only: SR2_POSITION / SR2_EXTRA1 = 25 must deliver.
```
cd ~/himat && source ~/himat-venv/bin/activate
python3 field/himat_field/app.py --source pi --world-dir ~/himat/field/pad/field_design \
    --config ~/himat/src/himat_control/config/hard_switch.yaml --stream-request never --max-s 180 \
    --out ~/himat_runs/2026-11-29_bench_observe
# meanwhile: hold ID 0 (large) in front of the front camera at 2-4 m, then ID 1 (small) 0.5-1.5 m under the down
# camera; tilt / move the drone by hand. Stop with Ctrl-C (or it ends after 180 s).
python3 field/tools/observe_summary.py ~/himat_runs/2026-11-29_bench_observe
vcgencmd get_throttled; vcgencmd measure_temp
```
**What to look for**
- **Console at start:**
  - `HiMAT detector (both cameras): decimate 2, threads 2, refine_edges on, rate cap 15 Hz per camera`, with NO
    "layout.yaml ... differs" note.
  - `HiMAT: vehicle sys 13 comp 1, mode ..., armed False; pose and attitude streaming`.
  - `[down] detector running: apriltag (AprilRobotics pywrap) ...` and `[front] ...`, each with decimate 2.0, threads 2.
- **observe_summary.py:**
  - `allow_commands: False`; `calibration` from cameras.yaml real_lens for down and front.
  - `fcu: target system 13 component 1, our ids [245, 191]`.
  - `streams_ok` (not stream_request / no_streams).
  - `camera down: start-up frames [[1088, 1456], ...]` and `camera front: start-up frames [[600, 960], ...]`; the front
    device is the by-id node.
  - No `camera_failed`, `app_abort` or camera ERROR.
  - `messages sent to the vehicle (logged): 0`.
  - `app_stop: received rates {LOCAL_POSITION_NED ~25, ATTITUDE ~25, GLOBAL_POSITION_INT ~25, HEARTBEAT ~1}`.
  - Observations: front ID 0 and down ID 1 at about 15 Hz while in view, with ranges matching the tape.
- **Pi and drone:**
  - In Mission Planner the mode never changes and the drone stays disarmed.
  - `get_throttled` = 0x0.
  - state.csv stays empty: the controller core only starts at >= 3.8 m (expected on the bench).

## 3. Field-app code of today
The Pi needs all of these for tonight's app: heartbeat target (system 13), 115200 default, stream fallback, GCS text,
tracked descent + touchdown guard. If unsure what is on the Pi, copy all of them:
```
scp field/himat_field/app.py field/himat_field/mav.py field/himat_field/localizer.py \
    field/himat_field/apriltag_detect.py field/himat_field/frames.py field/himat_field/charuco.py \
    field/himat_field/__init__.py <user>@<pi-host>:~/himat/field/himat_field/
scp field/tools/set_heading.py field/tools/bench_detect.py field/tools/capture_calib.py <user>@<pi-host>:~/himat/field/tools/
scp src/himat_control/himat_control/core.py src/himat_control/himat_control/handoff.py \
    <user>@<pi-host>:~/himat/src/himat_control/himat_control/
scp src/himat_control/config/hard_switch.yaml src/himat_control/config/perception_aware.yaml \
    <user>@<pi-host>:~/himat/src/himat_control/config/
scp src/himat_perception/himat_perception/transforms.py <user>@<pi-host>:~/himat/src/himat_perception/himat_perception/
```

## 4. Check on the Pi after copying (no Pixhawk needed)
```
cd ~/himat && python3 -c "import yaml; c=yaml.safe_load(open('field/pad/field_design/cameras.yaml')); print(c['front']['T_body_optical']['xyz_m'], c['front']['tilt_deg'])"
# expected: [0.18, 0.0, -0.095] 49.0
python3 field/himat_field/app.py --help | grep -E "tracked-descent|gcs-text|front-device|decimate|det-rate-hz"
python3 -c "import sys; sys.path.insert(0, 'field'); from himat_field.cameras import check_frame, startup_check; print('camera fix present')"
# camera check without detection (start-up check runs, then 10 s):
python3 field/tools/bench_detect.py --camera both --duration 10 --rate-hz 15 --label startup_check
```
