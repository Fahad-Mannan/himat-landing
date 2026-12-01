# M3: hard switch vs perception-aware handoff, G0 and G1 (label ArduPilot-SITL)

Batch `m3_g0g1` (data/batches/m3_g0g1, git-ignored), code 620f785 (all 40 runs clean), seeds
scripts/seeds/m3_seeds.txt (201-210), spawn.offset_max_m=1.0, spawn.yaw_max_deg=15, render profile full,
EKF3, handoff camera = down. Produced by `analysis/compare_paired.py data/batches/m3_g0g1/batch.csv
--baseline hard_switch --out results/m3`.

- summary.csv: per GPS level and variant (n = 10 each).
- paired.csv: per-seed paired differences (perception_aware - hard_switch), Wilcoxon p for information only.

Pilot-scale (n = 10 per cell). Ideal images; perception-aware noise model is a placeholder.
`setpoint_jump_m` = target change from HANDOFF entry to handoff_done (for perception-aware this spans the
2 s blend, so it is not a step); use `max_target_step_m_handoff` / `max_target_rate_mps_handoff` for smoothness.
