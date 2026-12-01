# Paper git tags and development commits

The paper (Data Availability; Sec. V.J) refers to git tags and commits of the development repository. This release is
built from the development tree at tag `paper-submit-candidate-2026-12-01`, minus the excluded files listed in
README.md and with paths and addresses redacted. That tag is recreated here on the latest release commit.

The other tags point to earlier development states, whose code differs from this release. They are listed here so
that each batch's code version can be identified, but they are not recreated, because a tag in this repository would point to different code. Each simulation run's summary records its development commit (`git_commit` in
data/batches/*/batch.csv), and so do the results READMEs.

| tag | development commit | date | code files changed since (src, field, sim, scripts, analysis, tests) | purpose |
|---|---|---|---|---|
| `analysis-field-2026-11-30` | 00d1d6c | 2026-11-30 | 5 | field: analysis scripts and processed outputs for 2026-11-30 (results/field_2026-11-30) |
| `field-2026-11-30-afternoon` | c32ec13 | 2026-11-30 | 19 | field: fix-z-ground code flown in the afternoon (G01b, F04-F19); app.py/core.py sha256 checked on the Pi |
| `field-2026-11-30-morning` | 3d2b1a9 | 2026-11-30 | 23 | field: code on the Pi for the morning observe flights F01-F03 |
| `paper-30pp-before-condense` | 9027443 | 2026-11-30 | 3 | Paper before condensing to ~20-22 pages |
| `paper-candidate-2026-11-30` | db993b4 | 2026-11-30 | 2 | Paper: Sec. VI notes the preliminary PX4 SITL version (ArduPilot used throughout); Sec. VII.A states the initial 37 deg design story with existing numbers |
| `paper-submit-candidate-2026-12-01` | 06e3a11 | 2026-12-01 | 0 | Corrected figures (shared paper style, Fig. 1 redraw, Fig. 3/4 label fixes, legends outside data, threshold labels) and corrected Table 3, in a separate Word file; overlap and plotted-data checks; main paper not rebuilt |
| `posthoc-td-fixes-2026-11-29` | d4a46b0 | 2026-11-30 | 24 | POST-HOC (not pre-registered, not flown): tracked-descent guard and cap fixes + G2 re-run (branch posthoc-td-fixes) |
| `sim-certified-G1-2026-11-27` | 4ffc2de | 2026-11-27 | 107 | ArduPilot-SITL: certified nominal G1 main batch, naive37 G1, tilt sweep (results/main_certified_G1, naive_vs_certified_G1, tilt_sweep_certified_G1) |
| `sim-fieldapp-decimate-2026-11-29` | 6f65717 | 2026-11-29 | 34 | ArduPilot-SITL: decimate 2 vs 1 (results/decimate_test) |
| `sim-fieldapp-latency-2026-11-29` | 2d04ec3 | 2026-11-30 | 24 | ArduPilot-SITL: field latency check; reference arm of the z-offset equivalence (results/latency_test) |
| `sim-fieldapp-rate-2026-11-29` | fa8b7e2 | 2026-11-29 | 44 | ArduPilot-SITL: pose stream 25 vs 50 Hz (results/field_app_sitl rate_25_vs_50) |
| `sim-fieldapp-td-test-2026-11-29` | 792a2a0 | 2026-11-29 | 38 | ArduPilot-SITL: field app tracked vs blind test (results/tracked_descent_test) |
| `sim-fieldapp-vs-ros-2026-11-29` | d13688a | 2026-11-29 | 79 | ArduPilot-SITL: field app vs ROS on paired seeds (results/field_app_sitl) |
| `sim-field-design-2026-11-29` | 0f95adf | 2026-11-29 | 51 | ArduPilot-SITL: field-design batch FD_main G1/G2 (results/field_design_G1, field_design_G2) |
| `sim-gpsfree-ref-gps-2026-11-28` | c6cb625 | 2026-11-29 | 83 | ArduPilot-SITL: GPS reference runs for the GPS-free confound check (results/gpsfree_certified_G1) |
| `sim-overnight-2026-11-28` | 2ed4aba | 2026-11-28 | 85 | ArduPilot-SITL: overnight 2026-11-28 batches A (G2, 6 methods), B (rate), C (GPS-free), D (stress) |
| `sim-tracked-descent-2026-11-29` | 41904fc | 2026-11-30 | 24 | ArduPilot-SITL: tracked descent follow-up TD_main G1/G2 (results/tracked_descent_main) |
| `sim-zoffset-equivalence-2026-11-30` | 79a80a3 | 2026-11-30 | 18 | ArduPilot-SITL post-hoc: fix-z-ground equivalence at offset 0 / +10.2 m (code = c32ec13 + docs) |

`posthoc-td-fixes-2026-11-29` points to a separate branch with the tracked-descent guard and cap fixes. Those fixes
were not flown and are not in this release's code (paper Sec. VII.E).
