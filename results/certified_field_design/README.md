# Certificate of the field design with the measured lever arms (2026-11-29)

Label: **theory** (size-aware certificate). Inputs: **bench** camera calibrations and **bench** lever arms. Detection limits
are the sim placeholders (mean tag edge >= 30 px, view <= 73 deg).
Produced by `analysis/certify_nominal.py --out results/certified_field_design`: grid.csv and summary.json; same
requirements and grid as results/certified_nominal_calibrated.

## Inputs (measured by Fahad 2026-11-29, label bench)

| quantity | value |
|---|---|
| front camera, base_link FLU | x +0.20, y 0.00, z -0.075 m |
| front camera tilt | 49.0 deg (phone inclinometer, drone level) |
| down camera, base_link FLU | x -0.02, y +0.02, z -0.17 m; straight down, image right = nose (Fahad will verify with a photo) |
| rest height | base_link 0.22 m above ground when landed |
| down lens half-angles | forward 23.98 deg, rear 22.22 deg |
| front lens half-angles | near 23.92 deg, far 25.51 deg |

The rest height goes into layout.yaml for the field world only. The sim airframe rests at 0.195 m.

The certificate is 2-D along the approach line, so the down camera's y offset (0.02 m) does not enter it. The h_land
budget includes it.

## Requirements
- C1: m_full >= +0.20 m over mount +/- 3 deg.
- C2: acquisition at the start, for every pitch in +/- 3 deg.
- C3: R_start >= 7 m.

## Field design: mount 49.0 deg, h_app 4.0 m, R_start 7.0 m to the guidance tag (6.35 m to the landing tag)

| quantity | value |
|---|---|
| m_full nominal | **+0.468 m** |
| m_full at mount - 3 deg (C1) | **+0.239 m** (requirement 0.20 m, 0.039 m to spare) |
| size-aware tilt window at h 4 m, R 7 m | theta_min 43.0 deg, theta_max 54.2 deg |
| slack to theta_max at mount + 3 deg (C2) | **2.19 deg** |
| guidance tag at the start, worst pitch | mean edge >= 49.5 px, view <= 60.0 deg |
| feasible? | yes. With either camera mounted reversed (conservative variant): no (m_full at mount - 3 is +0.10 m) |

Compared with the placeholder lever arms (results/certified_nominal_calibrated), m_full falls by about 0.11 m. The down
camera sits 0.17 m below base_link instead of 0.05 m, so its footprint is smaller. The front camera's 0.20 m forward
offset also changes m_full.

## Tilt tolerance (h_app 4.0 m, 0.05 deg steps)

| R_start | feasible mount range |
|---|---|
| 7.0 m | 48.55 - 51.15 deg |
| 7.25 m | 48.55 - 50.35 deg |
| 7.5 m | 48.55 - 49.55 deg |
| 8.0 m | none |

At h_app 3.75 m, R 7.0 m the range is 48.75 - 49.6 deg. Nothing is feasible at h_app <= 3.5 m.

**Flag: the measured 49.0 deg is only 0.45 deg above the C1 lower bound (48.55 deg).**
- The upper side has 2.15 deg of margin.
- A phone inclinometer error of 0.5 deg could put the real mount at the edge.
- The centre of the R 7.0 m window is 49.85 deg. Re-shimming the camera to about 50 deg would give +/- 1.3 deg both ways.
- That is Fahad's call; the sim uses the measured 49.0 deg as decided.
- At the start, hover within about +/- 0.25 m along the line: at 7.5 m, 49.0 deg still passes with 0.6 deg slack.

The earlier sim nominal (47.5 deg, R 8 m) no longer passes with the measured lever arms: m_full at mount - 3 is
+0.121 m, below the 0.20 m requirement.
