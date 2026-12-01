# Re-certification with the calibrated cameras (2026-11-29)

Label: **theory** (size-aware certificate) with **bench** camera calibrations. The detection limits are still the sim
placeholders (mean tag edge >= 30 px, viewing angle <= 73 deg) until the Pi bench detection model exists.
Produced by `analysis/certify_nominal.py --out results/certified_nominal_calibrated` (grid.csv, summary.json).
Grid: mount 35-56 deg (0.5 steps) x h_app 3-4 m (0.25) x R_start 7-14 m (0.25), 6235 designs.

## Camera inputs: true edge angles, not the pinhole FOV of K
Calibrations by Fahad on the Pi (bench; ChArUco on a monitor, measured square 35.25 mm; OpenCV 4.10, plumb_bob),
installed unchanged in sim/config/calib/:
- down_b0445_1456x1088.yaml (k3 fixed): 24 images, RMS 0.73 px.
- front_b0495_960x600.yaml: 30 images, RMS 0.64 px. 960x600 is binned (full FOV).

The edge pixels were undistorted with K and D and the real cx, cy, along the principal row and column
(`sim/himat_sim/geometry.edge_half_angles`; the round trip matches OpenCV `projectPoints` to < 1e-6 px; for this barrel
lens the edge midpoint is the minimum angle along the edge):

| half-angle from the optical axis [deg] | left | right | top | bottom | true FOV H x V | pinhole FOV of K |
|---|---|---|---|---|---|---|
| down B0445, 1456x1088 | 22.22 | **23.98** (forward) | 16.32 | 17.29 | 46.2 x 33.6 | 42.0 x 31.9 |
| front B0495, 960x600 | 36.86 | 37.26 | **25.51** (far) | **23.92** (near) | 74.1 x 49.4 | 72.2 x 49.0 |

- Mounting follows the config image axes. Down: image right = direction of travel, so the forward half-angle is the
  right one. Front: image bottom = towards the vehicle (near edge), top = far edge.
- The certificate now uses beta_d = 23.98 deg (forward). The front near and far edges enter separately: the near
  edge in m_full and theta_min, the far edge in theta_max. Before this, the sim and certificate used
  beta_d = 22.71 deg and a symmetric 53.13/2 = 26.57 deg from the 3.6 mm pinhole assumption.
- The front near half-angle is 2.65 deg smaller than assumed, so the margins shrink.
- The acquisition check projects the guidance-tag corners with the real front lens (K, D).
- **Conservative mounting variant:** if either camera were mounted rotated 180 deg, the smaller half-angle applies on
  every side. Column `feasible_conservative_mounting` in grid.csv.

## Requirements (unchanged except C3)
- C1: m_full >= +0.20 m for every effective tilt in [mount - 3, mount + 3] deg.
- C2: guidance tag acquirable at the start. This needs mount + 3 <= theta_max_full(R_start), and the placeholder
  pixel/view limits at every pitch in [-3, +3] deg.
- C3: R_start >= 7 m (was 8 m).
- One-pad layout, L_par = -0.65 m.
- Lever arms (still placeholders): down (0, 0, -0.05) m, front (0.15, 0, -0.03) m.

## Results
Feasible designs: none at h_app <= 3.25 m. At 3.5 m only mount 47.5-48 deg with R 7.0 m. At 3.75 m mount 47.5-49.5 deg
with R 7.0-7.75 m. At 4.0 m mount 47.5-51 deg with R 7.0-8.25 m (0.5 deg grid).

At h_app 4.0 m, the mount tilts that pass every requirement (0.05 deg steps):

| R_start to guidance tag | feasible mount range [deg] | conservative-mounting range [deg] |
|---|---|---|
| 7.0 m | 47.2 - 51.3 | 49.0 - 49.7 |
| 7.5 m | 47.2 - 49.7 | none |
| 8.0 m | 47.2 - 48.25 | none |

The lower bound (C1, m_full at mount - 3) does not depend on R. The upper bound (C2, theta_max) falls by about 3 deg
per metre of R.

| design (h_app 4.0 m) | m_full nominal | m_full at mount - 3 | slack theta_max at mount + 3 | acquisition px min / view max | feasible | conservative |
|---|---|---|---|---|---|---|
| 47.5 deg, R 8.0 m (current sim nominal) | +0.46 m | +0.227 m | 0.78 deg | 43.1 px / 63.2 deg | yes | no |
| 47.5 deg, R 7.0 m | +0.46 m | +0.227 m | 3.80 deg | 48.7 px / 59.9 deg | yes | no |
| **49.0 deg, R 7.0 m** | +0.58 m | +0.346 m | 2.30 deg | 49.1 px / 59.9 deg | yes | yes (m_full at mount - 3 +0.202 m) |
| 49.0 deg, R 7.5 m | +0.58 m | +0.346 m | 0.71 deg | 46.1 px / 61.6 deg | yes | no |

Your hand estimate is confirmed: 47.5 deg / 4 m still passes, with m_full +0.46 m nominal and +0.227 m at mount - 3. At
R 8 m the acquisition slack is small (0.78 deg).

## Recommended field design
- **Mount tilt 49.0 deg** (measured on the camera plate). As mounted it tolerates -1.8 / +2.3 deg of tilt error at R 7.0 m
  (feasible 47.2-51.3 deg). It is also feasible if a camera turns out to be mounted the other way round.
- **h_app 4.0 m.**
- **R_start 7.0 m** from the guidance-tag centre, which is 6.35 m from the landing-tag centre along the approach line.
- **Start-position tolerance.** With the full +/-3 deg pitch band, acquisition holds up to R 7.5 m at mount 49.0 deg
  (slack 0.71 deg) but not at 8.0 m. Place the start marker at 7.0 m and hover there within about +/-0.5 m along the
  line. At hover the pitch is near 0, so the 3 deg pitch allowance is not used at the start.

## Caveats
- The detection limits are sim placeholders (30 px, 73 deg); the Pi bench detection model may change the R range.
- The lever arms are placeholders; measure them on the airframe.
- The angles are measured along the principal row and column. The tags lie close to the approach line, so this is
  the relevant section.
- Mounting orientation (which image edge faces forward or down) must be checked on the airframe. The conservative
  column covers the reversed case.
- Sim rendering: Gazebo Harmonic with ogre2 cannot render Brown distortion. gz-sensors builds the model, but only the
  ogre1 engine has a distortion pass. The sim therefore renders an equivalent pinhole whose image edges sit at these
  true edge angles (asymmetric cx, cy; `calibration_render: equivalent_pinhole`).
  - Rendered intrinsics: down fx 1706.5 / fy 1801.1 / cx 696.5 / cy 526.9; front fx 635.6 / fy 651.7 / cx 476.1 /
    cy 310.5; D = 0.
  - This pinhole has the same FOV but a different pixel scale from the real lens. With barrel distortion the real
    lens magnifies more at the centre (down fx 1898 vs 1706) and less at the edges. Sim tag pixel sizes are therefore
    about 10 % smaller at the image centre than on the real down camera.
  - The real K and D go to cameras.yaml `real_lens`, which the field app uses on the Pi.

## SITL pilot with the calibrated cameras (2026-11-29; label ArduPilot-SITL, n = 2 per design)
Hard switch, G1, seeds 301-302, render profile `campaign` (equivalent pinholes above, 15 Hz), clean commit 8dbc8ca.
Batches pilot_calib_rec49_R7 (`--set cameras.front.tilt_deg=49.0 approach.altitude_m=4.0
approach.start_distance_m=6.35`) and pilot_calib_nom475_R8 (config defaults: 47.5 deg, 4 m, R 8 m).

| design | seed | touchdown err [m] | state path | co-visibility observed / predicted [s] | time to land from CORE [s] |
|---|---|---|---|---|---|
| 49.0 deg, R 7.0 m | 301 | 0.085 | nominal | 1.60 / 1.20 | 24.0 |
| 49.0 deg, R 7.0 m | 302 | 0.067 | nominal | 1.20 / 1.00 | 24.3 |
| 47.5 deg, R 8.0 m | 301 | 0.028 | nominal | 1.53 / 1.20 | 24.1 |
| 47.5 deg, R 8.0 m | 302 | 0.051 | nominal | 1.00 / 0.80 | 24.8 |

- 4/4 completed, all within 0.10 m. No back-off, abort or landing-tag loss. Detector processed_frac 1.0, both cameras
  at 15 Hz.
- Effective tilt (ground truth) median 49.1-49.2 deg and 47.6-47.8 deg.
- Rendering check (coverage logger, ground-truth projection with the rendered intrinsics vs detections, per run):
  - Down ID 1: frames predicted in view detected 262-273 of 262-278; predicted out of view detected 0-2.
  - Front ID 0: predicted in view detected 88-103 of 88-103; predicted out of view detected 2-10 (tag partly at the
    border).
  - Frames within 20 px of an edge: all detected.
  - Centroid error vs prediction: down 1.2-2.2 px median, front 0.2-0.6 px. This is the same as before the
    calibration change (C_ref_gps_G1: down 1.5-1.8, front 0.25-0.36 px), so the asymmetric intrinsics render as
    predicted.
- n = 2 per design: a smoke test, not a comparison. Runs are not bit-reproducible: a same-seed rerun can differ by up
  to about 6 cm. Descent: HiMAT v_desc 0.3 m/s to h_land 0.4 m, then LAND (PLND baselines use LAND_SPEED 0.5 m/s from
  3 / 6 m; not run here).
