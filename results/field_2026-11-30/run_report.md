Label: field (n = 16 command runs). Path abbreviations: S = SEARCH_GUIDANCE, AP = APPROACH, H = HANDOFF, AL = ALIGN, D = DESCEND, TD = TRACKED_DESCENT, L = LAND, done = DONE, LOST = LOST_LANDING, BO = BACKOFF, ABORT = ABORT. Pi CPU temperature / throttling: not logged.

| run | path | pilot_handover_h_rel_m | handoff_h_tag_m | handoff_overlap_m | td_exit | land_h_est_m | land_h_tag_est_m | override_cause | lost_landing_tag_h_m | blind_s | front_id0_frac_approach | down_id1_frac_descent | latency_front_p50_ms | latency_down_p50_ms | manual_err_m | est_err_m | est_sigma_m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| F04_cmd | S-AP-H-AL-D-TD-L-done | 4.94 | 3.95 | 0.647 | td_height | 0.261 | 0.447 |  | 0.9 | 2.19 | 0.993 | 0.982 | 59.8 | 80.2 | 0.1778 | 0.05 | 0.143 |
| F05_cmd | S-AP-H-AL-D-TD-L-done | 6.18 | 4.88 | 0.837 | td_height | 0.271 | 0.333 |  | 0.56 | 0.45 | 1.003 | 1.003 | 76.9 | 90.6 | 0.0254 | 0.045 | 0.11 |
| F06_cmd | S-AP-H-AL-D-TD-L-done | 4.46 | 4.22 | 0.773 | td_height | 0.273 | 0.335 |  | 0.76 | 0.85 | 0.704 | 1.004 | 58.2 | 97.3 | 0.0254 | 0.099 | 0.113 |
| F07_cmd | S-AP-H-AL-D-TD-L-done | 5.65 | 4.21 | 0.504 | td_height | 0.286 | 0.286 |  | 0.66 | 0.81 | 1.001 | 1.004 | 76.2 | 110.4 | 0.0254 | 0.053 | 0.146 |
| F08_cmd | S-AP-H-AL-D | 4.95 | 4.18 | 0.815 |  |  |  | battery failsafe (ArduPilot LAND) | 1.12 | 5.33 | 0.97 | 1.005 | 64.3 | 96.0 | 0.381 | 0.283 | 1.071 |
| F09_cmd | S-AP-H-AL-D-TD-L-done | 4.56 | 4.17 | 0.89 | td_height | 0.282 | 0.282 |  | 0.56 | 0.61 | 0.992 | 1.006 | 56.9 | 85.7 | 0.0254 | 0.126 | 0.134 |
| F10_cmd | S-AP-H-AL-D-TD-L-done | 5.16 | 5.53 | 1.136 | td_height | 0.29 | 0.299 |  | 0.57 | 0.9 | 0.998 | 1.0 | 73.9 | 104.5 | 0.0254 | 0.032 | 0.059 |
| F11_cmd | S-AP-H-AL-D-TD-L-done | 5.12 | 4.62 | 0.998 | td_height | 0.268 | 0.268 |  | 0.91 | 1.55 | 0.998 | 0.978 | 71.3 | 90.4 | 0.1016 | 0.112 | 0.157 |
| F12_cmd | S-AP-H-AL-D-TD-L-done | 4.56 | 4.04 | 0.321 | td_touchdown_guard | 0.694 | 0.694 |  | 0.6 | 0.89 | 0.997 | 1.001 | 70.8 | 87.6 | 0.0508 | 0.066 | 0.138 |
| F13_cmd | S-AP-H-AL-D-TD-L-done | 4.87 | 4.22 | 0.828 | td_height | 0.261 | 0.474 |  | 0.96 | 3.04 | 0.993 | 0.96 | 67.8 | 89.8 | 0.0254 | 0.346 | 0.458 |
| F14_cmd | S-AP-H-AL-D-TD-L-done | 5.13 | 4.49 | 0.098 | td_height | 0.251 | 0.302 |  | 0.68 | 1.22 | 1.006 | 0.994 | 68.5 | 78.9 | 0.0127 | 0.193 | 0.098 |
| F15_cmd | S-AP-H-AL-D-TD-L-done | 4.9 | 4.38 | 0.909 | td_height | 0.282 | 0.427 |  | 0.7 | 0.8 | 0.99 | 0.986 | 73.2 | 88.7 | 0.0127 | 0.026 | 0.098 |
| F16_cmd | S-AP-H-AL-LOST-AL-D-TD-L-done | 4.83 | 4.17 | 0.182 | td_height | 0.28 | 0.28 |  | 0.64 | 0.71 | 1.009 | 0.967 | 72.8 | 87.9 | 0.0254 | 0.048 | 0.035 |
| F17_cmd | S-AP-H-AL-LOST-AL-D-TD-L-done | 4.9 | 4.34 | 0.426 | td_height | 0.276 | 0.276 |  | 0.66 | 1.01 | 1.006 | 0.971 | 74.6 | 104.5 | 0.2032 | 0.155 | 0.126 |
| F18_cmd | S-AP-H-AL-LOST-AL-D-TD-L-done | 4.66 | 4.78 | -0.165 | td_height | 0.262 | 0.353 |  | 0.63 | 1.89 | 0.972 | 0.956 | 73.3 | 90.8 | 0.0508 | 0.3 | 0.436 |
| F19_cmd | S-AP-H-AL-LOST-AL-D-LOST-D-LOST-BO-AP-H-AL-LOST-BO-AP-H-AL-LOST-AL-D | 4.94 | 5.51 | -0.126 |  |  |  | battery failsafe (ArduPilot LAND) | 0.94 | 4.88 | 0.984 | 0.723 | 72.1 | 84.9 | 0.1796 | 0.32 | 0.739 |
