# M4: PLND-A baseline vs HiMAT hard switch / perception-aware, G0 and G1 (label ArduPilot-SITL)

Batch m4_plnda_g0g1 (data/batches/, git-ignored), code 7fb4d96, 60/60 clean, seeds 201-210 (paired across
methods and GPS levels), spawn offset <= 1 m, yaw <= 15 deg, EKF3, IMU noise on (ICM-45686 floor), h_app 3 m.
PLND-A = GPS waypoint to the GPS-surveyed landing tag (survey error from the same G-process, independent
seed stream), then ArduPilot LAND with PLND_TYPE=1 fed by plnd_bridge (MAVROS landing_target ~/raw, BODY_FRD).
- vs_plnd_a/: analysis/compare_paired.py ... --baseline plnd_a
- vs_hard_switch/: analysis/compare_paired.py ... --baseline hard_switch
err_at_h_land_m = ground-truth horizontal error when the vehicle descends through 0.4 m (all methods);
land_entry_err_m = error when LAND mode is requested (HiMAT: at 0.4 m; PLND-A: at 3 m over the survey point).
"success" = touchdown detected (no error threshold). Pilot scale (n = 10 per cell); ideal images.
