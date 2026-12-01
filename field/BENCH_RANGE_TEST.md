# Pi bench: both cameras at field settings, plus a short range test (tonight; label bench)

Props off, Pi on 3S + converter as in the power test. No Pixhawk connection is needed (bench_detect does not use
MAVLink). Copy the updated files first (field/PI_SYNC.md). Output goes to ~/himat/data/bench/<time>_<label>/; copy the
folders back to the OMEN under ~/himat/data/bench/.

## 1. Both cameras together at the field settings (60 s)
Field settings: decimate 2, 2 threads per camera, refine_edges on, 15 Hz cap per camera. These are now the
bench_detect defaults except the cap, which is given explicitly here:
```
cd ~/himat && source ~/himat-venv/bin/activate
python3 field/tools/bench_detect.py --camera both --decimate 2 --threads 2 --rate-hz 15 --duration 60 \
    --label "both_dec2_t2_15Hz_indoor_<tags in view>" --verbose
```
- **Expect:** both cameras at about 15 Hz processed (front: 40 Hz uncapped in your decimate-2 test). The summary line
  per camera shows processed Hz, detect p50/p95 and sensor -> result latency.
- The start-up check prints an error and exits within seconds if a camera delivers the wrong format.
- Also run it once without the cap (`--rate-hz 0`) for the headroom, and note `vcgencmd get_throttled` and the
  temperature after each run.

## 2. Range test with the printed tags (about 30 min)
One bench_detect run of 20 s per position, labelled with tag, distance and angle. Measure the distance by tape from
the camera lens to the tag centre. Keep the light constant and note it (indoor / hallway, lamps or daylight).

**Front camera (ID 0, 0.750 m black edge; flight case: range ~8 m at the start, viewing angle ~60 deg)**
- The front camera is tilted 49 deg down. Put a box under the nose so the inclinometer on the camera plate reads 0 deg
  (optical axis level).
- Fix the guidance tag upright (wall or door) at the camera height, facing the camera.
- Positions, 20 s each:
  - 4, 6, 8, 10, 12 m with the tag square to the camera;
  - at 8 m only, the tag turned 45 deg and 60 deg about its vertical axis.
```
python3 field/tools/bench_detect.py --camera front --decimate 2 --threads 2 --rate-hz 15 --duration 20 \
    --label "range_front_ID0_8m_0deg"
```
- Expected edge length (pinhole, fx 658 px at 960x600): 8 m about 62 px, 12 m about 41 px. Decimate 2 detects quads on
  a half-resolution image, so the effective size is about half that.
- The sim placeholder detection limit is 30 px (full resolution). Look at where the detection fraction drops below
  ~90 %.

**Down camera (ID 1, 0.169 m black edge; flight case: first detection around 4 m, full tag down to ~0.47 m base_link)**
- Drone level, landing tag flat on the floor under the down camera, camera heights 0.5, 1.0, 2.0, 3.0, 4.0 m. Lift
  the drone on a stand, ladder or stairwell; props off, hands clear of the props.
- If 3-4 m is not practical: put the drone on its side on a padded stand so the down camera faces the tag upright on
  a wall, at the same distances.
```
python3 field/tools/bench_detect.py --camera down --decimate 2 --threads 2 --rate-hz 15 --duration 20 \
    --label "range_down_ID1_3m"
```

**Record per run:** the printed summary (detection fraction of processed frames, decision margin median/p5, px median).
I'll turn the folders into a detection-vs-range table: label bench, n = frames per position.

## 3. Tag check tonight (no GPS needed; 20 s each; label bench)
Purpose: confirm both tags are detected with the field settings and the field tag sizes (ID 1 = 0.178 m), and that
each tag's "top" points along the approach, as in layout.yaml. The guidance tag lies beyond the landing tag; the drone
flies from the landing-tag side towards the guidance tag; both tag tops point the way the drone flies.

**Front camera (ID 0).** The drone must NOT stand on the floor: the front camera is then only ~0.12 m high and,
tilted 49 deg, sees the floor only 0.04-0.29 m ahead. Either:
- drone level on a table (~0.75 m): the big tag's centre 0.65-1.6 m ahead of the camera on the floor (use ~1.1 m); or
- drone held level, front camera ~1.3 m above the floor: the big tag's centre 0.8-2.6 m ahead (2 m works).

The nose points along the approach (towards the big tag, over the small one).
```
cd ~/himat && source ~/himat-venv/bin/activate
python3 field/tools/bench_detect.py --camera front --decimate 2 --threads 2 --rate-hz 15 --duration 20 \
    --label tagcheck_front_ID0
```
**Down camera (ID 1).** Drone held level about 1 m above the small tag, nose pointing along the approach (from the
small tag towards the big tag):
```
python3 field/tools/bench_detect.py --camera down --decimate 2 --threads 2 --rate-hz 15 --duration 20 \
    --label tagcheck_down_ID1
```
**Read both:**
```
python3 field/tools/tag_check.py ~/himat/data/bench/*_tagcheck_front_ID0 ~/himat/data/bench/*_tagcheck_down_ID1
```
Prints per camera and tag:
- detection rate (frames with the tag / processed frames) and the processed rate in Hz;
- range: median camera -> tag distance from PnP with the real lens and the field tag sizes. Compare with a tape from
  the lens to the tag centre: a ~5 % mismatch would point at the tag size or the calibration;
- decision margin (median, p5) and pixel size;
- top-edge rotation of the tag in the image (0 = up, +90 = right): expected ~0 deg on the front camera and ~+90 deg on
  the down camera, with "OK" within +/- 30 deg.
  - Front near 180 deg or down near -90 deg: that tag is turned around (top towards the approaching drone).
  - About +/-90 deg off: it is turned sideways.
  - Fix the tag (or the drone heading), not layout.yaml.
  - Verified with the AprilRobotics detector on rendered tags, and against SITL detections (front +2 deg, down +97 deg).
