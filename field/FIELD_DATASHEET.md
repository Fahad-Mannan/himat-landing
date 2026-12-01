# HiMAT field data sheet (one row per flight; label `field`)

Fill on paper at the site, then type it into `data/field/<date>/field_datasheet.csv` (columns as
field/field_datasheet_template.csv). The `run` column must equal the app's `--out` folder name; that is how
analysis/process_field_runs.py joins the sheet to the logs. Don't move the drone before the tape measurement.

## Per session (once, top of the sheet)
date, site name (no coordinates in the repo), people, firmware (ArduCopter 4.6.3), parameter file name applied
(pixhawk6x_himat_field_2026-11-29.param; param_diff vs today's Refresh Params: only automatic differences y/n),
calibration files used (down / front), pad photo taken (y/n), tape and inclinometer used.
Sim vs field differences (record at the top of every session sheet; details in FIELD_PARAMS.md):
- Front camera (+0.18, 0, -0.095) m, tilt 49.0 deg (sim +0.20, 0, -0.075). Down camera (-0.02, +0.02, -0.17) m (same).
- Landing tag ID 1 black edge 0.178 m (sim 0.169); guidance ID 0 0.750 m; centre spacing 0.65 m.
- Detector decimate 2, 2 threads, 15 Hz cap (sim decimate 1). Bench: front 14.96 Hz, down 14.93 Hz capped; sensor ->
  result p50 front 73-74 ms, down 114-128 ms (sim ~25 ms).
Re-measure and note any change (tape for tags and spacing, inclinometer for tilt).
Camera orientation check (bench_detect + field/tools/tag_check.py, drone level, nose along the approach): down camera
about 1.1 m over ID 1 -> ID 1 top edge about +90 deg; front camera with ID 0 in view (table or held, see
BENCH_RANGE_TEST.md section 3) -> ID 0 top edge about 0 deg; both "OK" within +/- 30 deg. Record date, result and
whether any camera was moved, rotated or unplugged.
- Last check (Fahad, night 2026-11-29/30):
  - Down camera found 90 deg off (nose at image top, -2 deg) and rotated about its own centre to nose = image right;
    re-check +89 deg OK, 100 % detection at 14.7 Hz, margin 147, range 1.16 m; lens untouched; position unchanged.
  - Front camera USB reconnected to the same port: by-id path found, 15.0 Hz, no errors.
Switch check props off (y/n): SwC (CH9) up/middle/down = Loiter/Guided/Land; SwB (CH8) down = Loiter; SwD (CH10)
down = RTL.

## Per flight

| field | how |
|---|---|
| run | app `--out` folder name, e.g. 2026-12-05_F03_cmd |
| flight_no, battery, pilot | flight number of the day, battery ID, pilot |
| mode | observe / command |
| config | controller yaml (hard_switch.yaml, ...) |
| front_tilt_deg_measured | inclinometer on the front-camera plate, deg nose-down from horizontal |
| pad_spacing_m_measured | tape, landing-tag centre to guidance-tag centre, m |
| approach_bearing_true_deg | true compass bearing of travel (start -> pad), deg |
| start_dist_to_guidance_m | start point to guidance-tag centre along the approach line, m (marker on the ground) |
| start_lateral_offset_m | start point sideways from the approach line, m (+ right of travel) |
| start_height_m | height at hand-over to GUIDED, from the GCS, m |
| start_heading_err_deg | nose direction vs approach bearing at hand-over, deg (estimate) |
| wind_speed_mps, wind_gust_mps, wind_dir_from_deg | handheld anemometer at ~2 m, 1-min mean and max; direction the wind comes FROM |
| light | overcast / sun / low sun (sun elevation if known) |
| shadow_on_pad | none / partial (on which tag) / full |
| surface | grass / asphalt / dirt / ... under the pad |
| touchdown | yes / no (no = pilot took over before touchdown) |
| touchdown_fwd_cm | tape, from the landing-tag CENTRE to the point on the ground under the PIXHAWK CENTRE (plumb line): forward / back along the approach, + = beyond the tag (towards / past the guidance tag), - = short of it |
| touchdown_right_cm | same, left / right: + = right of the direction of travel, - = left |
| touchdown_err_cm | optional: the direct distance, if also taped (the script uses hypot(fwd, right) and cross-checks this) |
| switches_at_start | SwC / SwB / SwD positions when the app started its run (COMMAND: SwC middle, SwB up, SwD up after hand-over) |
| handover_height_m | height when SwC went to Guided (from the GCS) |
| pilot_override | yes / no; if yes, which switch (SwC up / SwB down / SwC down / SwD down) or failsafe, and why |
| notes | anything unusual: GPS warnings, EKF messages, detection dropouts seen on the GCS, gusts at touchdown |
