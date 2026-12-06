# Synthetic validation of SlamGraphOptimizer (SIMULATED data, not real experiments)

Each row averages 12 random trials (different VIO drift, noise and outliers). ATE = RMSE of position error against the known true path. Baseline = raw VIO (no marker corrections); SLAM = VIO + ArUco graph optimization.

| Experiment | Raw VIO ATE (m) | VIO+ArUco ATE (m) | Raw final err (m) | SLAM final err (m) | Raw drift/m | SLAM drift/m | Marker pos. err (m) | LC residual before→after (m) | Longest no-marker (s) | Detect rate | Max solve (ms, PC) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1_simple_L_path | 0.114 ± 0.040 | 0.106 ± 0.027 | 0.163 | 0.165 | 0.0181 | 0.0184 | 0.145 | 0.112 → 0.035 | 2.0 | 73% | 82.7 |
| 2_marker_loss_path | 0.132 ± 0.042 | 0.116 ± 0.075 | 0.161 | 0.113 | 0.0094 | 0.0066 | 0.100 | 0.061 → 0.024 | 10.2 | 48% | 89.7 |
| 3_closed_loop | 0.145 ± 0.039 | 0.116 ± 0.037 | 0.195 | 0.107 | 0.0113 | 0.0062 | 0.125 | 0.060 → 0.025 | 1.0 | 89% | 86.5 |
| 5_difficult_condition | 0.241 ± 0.081 | 0.252 ± 0.061 | 0.296 | 0.290 | 0.0172 | 0.0169 | 0.264 | 0.132 → 0.051 | 2.8 | 40% | 85.9 |
| 6_three_laps_long_run | 0.282 ± 0.072 | 0.103 ± 0.052 | 0.348 | 0.099 | 0.0077 | 0.0022 | 0.107 | 0.058 → 0.027 | 1.0 | 91% | 92.7 |
| 4_repeat_run_relocalization | 0.225 ± 0.068 | 0.124 ± 0.046 | 0.294 | 0.143 | 0.0171 | 0.0083 | 0.121 (saved-map anchors: 0.121) | n/a | n/a | n/a | 67.9 |

Repeat run: relocalized in 100% of trials, mean time to relocalize 1.0 s, mean initial offset corrected 0.239 m. The raw-VIO baseline here has NO map registration, so its error includes the start-pose offset between sessions (0.25 m, -0.15 m, 5 deg).

## Notes
- Simulated detections use range-dependent Gaussian noise plus outliers/dropouts (see `Cfg` in SlamSimulation.java).
- Max solve time is measured on a PC JVM; a phone is typically several times slower.
- Closed-loop ATE gains come mainly from re-observing early markers at the end of the path.
