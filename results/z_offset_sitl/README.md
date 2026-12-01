# SITL check of the ground-z fix with an injected EKF-origin offset (2026-11-30; label ArduPilot-SITL)

Field app (branch fix-z-ground), tracked descent, hard switch, field design, G1, seed 401, n = 1 run per arm. The offset
is injected with HIMAT_SIM_Z_OFFSET (every pose z the app receives + 10.2 m, as LOCAL_POSITION_NED on the drone at the
second arm on 2026-11-30). Runs: data/runs/zoff/ (git-ignored). Script: the two run_once.py calls in the commit message.

| run | offset | state path | CORE at h_rel / z_ground | app z range | tracked-descent exit | touchdown error |
|---|---|---|---|---|---|---|
| fix, offset | 10.2 m | SEARCH..APPROACH..HANDOFF..ALIGN..DESCEND..TRACKED_DESCENT..LAND..DONE | 3.82 m / 10.20 m | 9.98-14.18 m | height rule, 0.270 m | 0.091 m |
| fix, no offset | 0 | same | 3.82 m / -0.002 m | -0.01-3.98 m | height rule, 0.273 m | 0.062 m |
| main 3d2b1a9 (fa_td_G1, 2026-11-29) | 0 | same | (no z_ground) | -0.04-3.98 m | height rule, 0.270 m | 0.114 m |

- With the offset the vehicle still flew 4 m above the ground (z 14.18 = 10.20 + 3.98) and landed normally.
- Touchdown differences (6-11 cm) are within same-seed repeatability (up to ~6 cm) plus G1 seed-to-seed spread; n = 1.
- The offset run is marked git_dirty: it started from the working tree seconds before commit d667d7a with the same
  files (only the commit happened in between).
- Not exercised in SITL: the --pilot-takeoff hand-over (no pilot in SITL); covered by field/test/test_app_logic.py.
