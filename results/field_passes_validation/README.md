# Field pass analysis: validation on SITL (label ArduPilot-SITL)

Tools checked here (written 2026-11-30 for tonight's field data):
- `analysis/field_passes.py`: perception passes (last front ID 0 / first down ID 1, heights, along-track positions,
  observed overlap vs predictions) and the front-range hover check. Reads only what the field app logs (obs.csv,
  events.jsonl, meta.json), optionally the Pixhawk dataflash .BIN for the barometer.
- `analysis/process_field_runs.py`: run kinds (observe_carried / observe_flight / command), tracked-descent exit
  reason and LAND height, taped touchdown error from `touchdown_fwd_cm` / `touchdown_right_cm`.
- Unit tests: `field/test/test_field_passes.py` (10 tests: estimators exact to 0.01 deg on synthetic detections with
  lever arms, projection = certificate at zero attitude, hover window with 5 cm detection noise, run kinds, taped
  touchdown incl. the cross-check against touchdown_err_cm).

Not bit-reproducible SITL; numbers below are ArduPilot-SITL, ideal Gazebo images (no blur / noise).

## 1. Ground truth check (n = 2 shadow runs, validation.csv)

`scripts/run_once.py --field-app-shadow`: the ROS stack flies hard switch, G1, seed 307, field design, with the approach
height overridden to 2.5 m and 4.0 m (data/tmp_configs/hs_happ*.yaml in ~/himat-dev); the field app observes the same
images in OBSERVE mode. `analysis/validate_field_passes_sitl.py` compares the analysis with Gazebo ground truth.

| quantity | 2.5 m run: analysis / truth | 4.0 m run: analysis / truth |
|---|---|---|
| height at first down ID 1 [m] | 2.498 / 2.501 | 4.016 / 4.009 |
| along-track s at first down ID 1 [m] | -0.926 / -0.911 | -1.805 / -1.781 |
| along-track s at last front ID 0 [m] | -0.630 / -0.607 | -1.026 / -1.013 |
| theta_eff at the front endpoint [deg] | 50.08 / 50.14 | 51.14 / 51.22 |
| pitch at the first down detection [deg] | -0.06 / -0.03 | -2.09 / -2.27 |
| heading offset from the approach [deg] | 2.6 / 4.0 | 6.6 / 4.0 |
| observed overlap [m] | 0.296 | 0.779 |
| certificate m_full(h, theta_eff) [m] | 0.311 | 0.628 |
| projection, endpoint attitudes [m] | 0.295 | 0.755 |

Heading uses roll = 0 and is the least accurate quantity (1.4-2.6 deg here).

## 2. Command runs (n = 20: field app, tracked descent, hard switch, G1 and G2 seeds 401-410; sitl_runs/)

Data: the pre-registered tracked-descent test runs (data/batches/fa_td_G1, fa_td_G2). Touchdown "tape" is made from
Gazebo ground truth by `analysis/sitl_datasheet.py` (fwd/right of the landing-tag centre); hypot(fwd, right) matches the
batch's touchdown_err_m within 0.2 cm on all 20. `process_field_runs.py` then reproduces: 15/20 within 0.10 m, 20/20
within 0.30 m, median 0.077 m; every run left tracked descent by the height rule (LAND at 0.26-0.29 m).

Approach passes (first pass of each run, sitl_runs/passes.csv): the hand-over had an overlap in 20/20 (gap_s < 0).
Observed overlap median 0.821 m (0.368-0.883). Observed minus certificate: median +0.230 m (+0.090 to +0.373), so the
certificate was conservative in every run. Observed minus projection: median +0.041 m (-0.032 to +0.220), |error| p90
0.132 m. Re-approach passes after a back-off are reported as pass_index 2+ (one in G2 s0404 at 1.7 m).

### Why the projection under-predicts at large heading offsets (border_check.json, n = 22 incl. the shadow runs)

The app kept detecting the guidance tag in the front camera with a tag corner up to 27.7 px OUTSIDE the image (ground-
truth border distance at the last front detection: median -11.4 px, -27.7 to +9.1 px). AprilTag fits the quad edges
from the visible part (noted on 2026-11-27 for apriltag_ros, scripts/coverage.py). With a heading offset one corner
leaves the image first, so "all four corners in view" ends earlier than the detection does: correlation of the residual
with the border distance -0.70, with |heading| +0.69. The down camera's first detection matches the full-tag model
(border +2.9 px median). On real images (blur, exposure) this tolerance may differ; the field passes measure it.

## Notes for the field analysis

- Prediction at the height actually flown: `pred_m_full_at_flown_m` is the paper's certificate with h = mean
  tag-measured height at the two endpoints and theta_eff at the front endpoint. The certificate assumes the down camera
  points straight down; the vehicle's pitch at the down endpoint (here -2 deg at 4 m, decelerating) is what makes the
  certificate differ from the projection. `pred_overlap_projected_endpoint_attitude_m` includes it.
- Heights: h_tag (from the tag, above the tag plane) is the primary one; h_ekf and baro_alt are relative to the EKF
  origin / take-off level (add ~0.22 m rest height for "above ground"). The baro needs the .BIN (`--bin`); it is
  aligned by cross-correlating EKF altitude (SITL test: correlation 0.99999).
- Hover check: detection fraction is an ESTIMATE (rate / 15 Hz cap): the app logs only frames with a detection. The
  per-window longest gap is also reported. No hover existed in the SITL runs; the window logic is unit-tested only.
