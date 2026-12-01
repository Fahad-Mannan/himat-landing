# HiMAT: Hierarchical Multi-AprilTag guidance and precision landing

Code and processed data for the paper

> F. Mannan, R. Morris, S. Dodge and M. Hassanalian, "Hierarchical Multi-AprilTag (HiMAT) Guidance and Precision
> Landing for GPS-Denied UAV Operations," New Mexico Institute of Mining and Technology, 2026 (see `CITATION.cff`).

HiMAT is a two-camera, two-AprilTag landing system for a small multirotor running stock ArduPilot. A large guidance tag
(ID 0) is tracked by a forward camera tilted down. A small landing tag (ID 1) on the same pad is tracked by a downward
camera. Guidance passes from a navigation source (GPS, or a local source), to the forward camera on the large tag, to
the downward camera on the small tag, and to a tracked descent. The autopilot's LAND mode takes over at about 0.3 m. A
closed-form, size-aware coverage certificate (`sim/himat_sim/geometry.py`, `analysis/certify_nominal.py`) chooses the
camera tilt, approach height and start distance before flight. The controller runs as ROS 2 nodes against ArduPilot
SITL and Gazebo in simulation, and as a ROS-free Python application on a Raspberry Pi 4 on the vehicle.

Every result is labelled by origin: `ArduPilot-SITL`, `bench`, `field` or `theory` (`old-PX4-SITL` for the
preliminary version).

## Repository layout

| Path | Contents |
|---|---|
| `sim/` | World generator (`himat_sim`), configs (`config/default.yaml`, camera calibrations in `config/calib/`), SDF templates, tag images |
| `src/` | ROS 2 packages: `himat_control` (controller core, hand-over, node), `himat_perception` (tag localizer, tag external navigation), `himat_baselines` (ArduPilot precision-landing baselines), `himat_simtools` (GPS error injector, tools), `himat_bringup` (launch, ArduPilot SITL parameter files), `himat_msgs` |
| `src/himat_bringup/params/` | `himat.parm` (SITL), `himat_plnd.parm` (precision-landing baseline), `himat_extnav.parm` (GPS-free mode) |
| `field/` | Raspberry Pi field application (`himat_field`), tools, pad and camera files, runbook and parameter proposal |
| `scripts/` | World generation, batch runner, campaign definitions, coverage logger, GPS-noise fit |
| `analysis/` | Analysis scripts (statistics, certificate, field processing, touchdown estimate, entry window) |
| `results/` | Processed results behind every figure and table, one folder per batch or analysis, each with a README |
| `results/holm_field_design_G1.csv` | All 15 raw and Holm-adjusted p-values of the field-design G1 family (paper Sec. VII.D) |
| `data/field/2026-11-30/` | Companion-computer run logs of the field flights (`obs.csv`, `state.csv`, `events.jsonl`, `meta.json`; local EKF frame only) |
| `data/batches/*/batch.csv` | Per-run summaries of every simulation batch |
| `paper/figures/` | Scripts that make the paper figures and tables, and their outputs |
| `docs/A_PRIORI_PLANS.md` | Analysis plans specified in advance, copied verbatim from the dated development commits |
| `docs/TAGS.md` | The paper's git tags and their development commits |
| `tests/`, `field/test/` | Unit tests |

## Software versions (as used for the paper)

- Ubuntu 24.04.5 LTS; ROS 2 Jazzy; Gazebo Harmonic (gz-sim 8.15.0, ROS vendor packages, `ros-jazzy-ros-gz` 1.0.25)
- ArduPilot ArduCopter 4.6.3 (tag `Copter-4.6.3`) SITL; ardupilot_gazebo (commits in `sim/templates/vendor/`)
- MAVROS 2.16.0; apriltag_ros 3.4.0 (apriltag 3.4.5)
- Python 3.12.3, numpy 2.5.5, scipy 1.18.1, pymavlink 2.4.50, PyYAML 6.0.4, matplotlib 3.11.2, Jinja2 3.1.2,
  OpenCV 5.1.0, Pillow 10.2.0
- Field: Raspberry Pi 4, Raspberry Pi OS 64-bit (Debian 13), libcamera 0.7.1, picamera2, OpenCV, AprilTag C
  library (Python bindings), pymavlink; Pixhawk 6X with ArduCopter 4.6.3

## Reproducing the figures and tables

Run from the repository root. Float numbers follow the paper (numbered by first citation).
`paper/figures/corrected/` holds the figures redrawn in the shared paper style (`paper/figures/paper_style.py`);
`paper/figures/` holds the versions in the submitted manuscript.

| Paper item | Source data | Command |
|---|---|---|
| Fig. 1 architecture, Fig. 3 frames, Fig. 6 GPS fit, Fig. 14 field timeline (F05), Fig. 15 touchdown 2-panel | `results/gps_noise`, `results/field_2026-11-30`, `data/field/2026-11-30` | `python paper/figures/make_paper_extras.py --field-runs data/field/2026-11-30` (writes `paper/figures/corrected/`) |
| Fig. 4 geometry, Fig. 5 margin vs tilt, Fig. 7 tilt sweep, Fig. 8 naive vs certified, Fig. 9 field-design errors, Fig. 10 tracked vs blind, Fig. 12 field hand-overs | `results/certified_field_design`, `results/figures_certified_G1/*.csv`, `results/figures_field_design/fig_FD_*_error.csv`, `results/tracked_descent_main/pairs.csv`, `results/field_2026-11-30/passes/passes.csv` | `python paper/figures/make_paper_figures.py` (writes `paper/figures/corrected/`) |
| Fig. 2, 11, 13 photos | original photos (not released: camera metadata); the released PDFs/PNGs are metadata-free crops | `paper/figures/make_photo_figures.py` (needs the originals) |
| Table 9 hand-overs, Table 10 field runs | `results/field_2026-11-30/field_runs.csv`, `passes/passes.csv` | `python analysis/field_figures.py --runs results/field_2026-11-30/field_runs.csv --passes results/field_2026-11-30/passes/passes.csv --out results/field_2026-11-30/figures` |
| Table 5 simulation outcomes with CIs | `results/*/summary.csv`, `data/batches/*/batch.csv` | `python paper/figures/make_paper_tables.py --batches data/batches` |
| Table 6 tracked descent | `results/tracked_descent_main` (`pairs.csv`, `summary.json`, `extra_stats*`) | `analysis/` scripts named in `results/tracked_descent_main/README.md` |
| Table 7 additional checks, Table 8 post-hoc checks | `results/tilt_sweep_certified_G1`, `naive_vs_certified_G1`, `rate_*`, `stress_certified_G1`, `gpsfree_certified_G1`, `gpsfree_touchdown_gap`, `field_app_sitl`, `decimate_test`, `latency_test`, `tracked_descent_test`, `field_passes_validation`, `z_offset_equivalence` | see each folder's README |
| Table 3 parameters (incl. PLND) | `src/himat_control/config/*.yaml`, `src/himat_bringup/params/*.parm` | - |
| Table 11 field measurements | `results/field_2026-11-30` (`run_report.csv`, `touchdown_estimate/`, `flight_dynamics.csv`, `front_rate_bins.csv`, `passes/`) | `analysis/process_field_runs.py`, `field_passes.py`, `field_touchdown_estimate.py`, `field_run_report.py`, `field_flight_dynamics.py`, `field_front_rate_bins.py` (see `results/field_2026-11-30/README.md`) |
| Table 12 simulation vs field; certificate values | `results/certified_field_design`, `results/field_2026-11-30` | `python analysis/certify_nominal.py --out results/certified_field_design` |
| Entry window (Sec. V.C) | certificate code | `python analysis/entry_window.py --out results/entry_window_field_design` |
| Holm family (Sec. VII.D) | `results/field_design_G1/paired.csv` | `results/holm_field_design_G1.csv` |
| Holm sensitivity check over the six Table 6 McNemar tests (Sec. VII.C) | `results/tracked_descent_main/pairs.csv` | `results/holm_tracked_vs_blind_mcnemar.csv` |
| Figure checks: overlaps, style, plotted data vs the original figure code | original scripts at a git ref; raw batch data (not released) for Figs. 7-9 | `python paper/figures/verify_figures.py --base <ref>` (writes `paper/figures/corrected/figure_checks.json`) |
| PLND camera-offset sensitivity (Sec. VI) | per-run SITL summaries, ground truth and dataflash parameters (not released) | `python analysis/plnd_camera_offset.py --batches <batches dir> --out results/plnd_camera_offset_sensitivity` (outputs: `per_run.csv`, `summary.json`) |

Some processing steps need inputs that are **not released**. Their processed outputs are in `results/`:
- the autopilot dataflash logs (`.bin`), which contain GPS positions of the field site: clock alignment, the log-based
  touchdown estimate and EKF diagnostics;
- the per-run SITL logs of the simulation batches: `analysis/gpsfree_touchdown_gap.py`, `analysis/plnd_camera_offset.py`,
  coverage logs.

Re-running the simulations (`scripts/run_batch.py` with `scripts/campaigns/*.yaml`) needs ROS 2 Jazzy, Gazebo
Harmonic, ArduPilot SITL and ardupilot_gazebo as listed above. Runs are not bit-reproducible: same-seed repeats differed
by up to about 6 cm.

## Git tags

The latest release commit is tagged `paper-submit-candidate-2026-12-01`: the paper's submitted version. The paper's other tags (simulation batches, field code, field analysis) refer to commits of the development
repository. `docs/TAGS.md` maps each one to its development commit.

## What is not included

- Autopilot logs (`.bin`, `.tlog`) and any data with GPS positions of the flight sites.
- Original photographs (camera metadata).
- Raw SITL run directories (images, dataflash logs); per-run summaries are in `data/batches`.
- The manuscript sources.

## Licenses

Code: MIT (`LICENSE`). Processed data: CC BY 4.0 (`DATA_LICENSE`). Third-party files keep their licenses:
- ardupilot_gazebo excerpts in `sim/templates/vendor/` (LGPL-3.0);
- AprilTag images in `sim/assets/tag36h11/` (BSD 2-Clause).
