# StrideSense IE415 — Visual–Inertial SLAM with ArUco Fiducial Anchors

Android (Java) app for **IE415 Control of Autonomous Systems**, built as **Architecture A (Mobile System)**.
A person walks through a room holding the phone. The app tracks the phone with ARCore visual–inertial
odometry (VIO), detects ArUco markers with OpenCV, builds a persistent marker map, corrects drift with a
pose-graph optimiser whenever markers are re-observed, and can relocalise in a later run from a saved map.

> **Honest scope statement.** ARCore provides the VIO (camera + IMU fusion). We did **not** write a VIO
> from scratch. What we implemented is the marker measurement model, landmark mapping, the pose-graph
> optimiser, relocalisation, the user interface, the logging and the evaluation tools — see the table below.

## 1. What we implemented vs. what we reuse

| Component | Status | File |
|---|---|---|
| Camera pose, camera–IMU fusion (VIO) | **Reused** — ARCore 1.56 | `ArCameraPreview.java` |
| Marker detection (`DICT_4X4_50`) | **Reused** — OpenCV 4.12 `ArucoDetector` | `ArucoTracker.java` |
| Marker 6-DoF pose `Ck_T_Mi` via PnP, IPPE-square, reprojection-error gate (4.5 px), OpenCV→ARCore axis conversion | **Implemented / configured by us** | `ArucoTracker.java` |
| Camera intrinsics (ARCore factory values or our own chessboard calibration) | **Implemented** (calibration tool + entry dialog) | `CameraCalibration.java`, `tools/calibrate_camera.py` |
| Raw accelerometer + gyroscope logging with hardware timestamps | **Implemented** | `ImuLogger.java` |
| IMU ↔ camera clock-offset check | **Implemented** (offline) | `tools/imu_analysis.py` |
| Landmark initialisation `W_T_Mi = W_T_Ck · Ck_T_Mi` | **Implemented** | `SlamGraphOptimizer.java` |
| SE(2) pose-graph + landmark **non-linear least squares** (Levenberg–Marquardt, Huber loss, yaw included) | **Implemented** | `SlamGraphOptimizer.java` |
| Loop closure from re-observed markers, residual before/after | **Implemented** | `SlamGraphOptimizer.java` |
| Relocalisation from a saved marker map (fixed anchors) | **Implemented** | `SlamGraphOptimizer.java`, `MainActivity.java` |
| Baseline mode (VIO only) vs VIO + ArUco, both exported | **Implemented** | `MainActivity.java` |
| User interface: record, status, save/load, map, markers, diagnostics, JSON/CSV export | **Implemented** | `MainActivity.java`, `TrajectoryView.java` |
| Metrics, plots, replay | **Implemented** | `tools/evaluate_slam.py`, `run_demo.py` |
| Desktop validation of the optimiser on simulated walks | **Implemented** | `sim/` |

## 2. Method

**Frames.** `W` = map frame (floor plane, origin = start pose of the run). `C_k` = camera at keyframe *k*. `M_i` = marker *i*.
The map is 2-D: ARCore's vertical axis is separated and logged as height.

**State.** Keyframe poses `X_k = (x, y, θ)` and landmark positions `L_i = (x, y)`.
(The full VIO state `[p v q b_a b_ω]` lives inside ARCore.)

**Marker measurement.** PnP gives `Ck_T_Mi`. The marker position in the platform frame is
`z_ki = R(θ_k)ᵀ (L_i − t_k)`. A new marker is initialised at `L_i = t_k + R(θ_k) z_ki`.

**Optimisation.**

    min  Σ_k ‖ r_odom(X_k, X_k+1) ‖²_Σk  +  Σ_(k,i) ρ_Huber( ‖ r_marker(X_k, L_i, z_ki) ‖_Λki )

with `r_odom = [R(θ_a)ᵀ(t_b − t_a) − d_ab ; wrap(θ_b − θ_a − Δθ_ab)]` and `r_marker = R(θ_k)ᵀ(L_i − t_k) − z_ki`.
Odometry σ grows with distance and turning; marker σ grows with range. The solver is Levenberg–Marquardt with a
dense Cholesky solve over at most 120 sub-sampled keyframes; the other poses are regenerated from the recorded
odometry. Gauge: pose 0 is fixed, or, in relocalisation mode, the saved-map markers are fixed.

**Relocalisation.** `LOAD MAP (RELOC)` loads a saved session's markers as fixed anchors. The first sighting of an anchor
snaps the new run onto the saved map (translation); later sightings refine translation **and** rotation in the graph.
Reported "relocalisation error" is the size of the offset that was corrected on the first sighting.

## 3. Build and run

Requirements: Android Studio (Koala or newer), JDK 17, Android SDK 35, a phone that supports **ARCore**
(Google Play Services for AR). Minimum SDK 24.

```
git clone https://github.com/bariajayraj13/strideSense
# open the folder in Android Studio, let Gradle sync (downloads ARCore 1.56.0 and OpenCV 4.12.0 from Maven)
# Build > Build APK(s)    or    ./gradlew assembleDebug
# APK: app/build/outputs/apk/debug/app-debug.apk
```

A prebuilt APK is attached to the GitHub Release `v1.0-ie415` as a fallback.

## 4. Running the five required experiments (real data)

1. Print `PRINT-ARUCO-10-MARKERS-A4.pdf` at 100 % scale; each marker must measure **120 mm** (check with a ruler).
2. Tape 6–10 markers flat on the walls at 1.2–1.6 m height. Measure their positions from a chosen origin
   (the spot and direction where you start the app) and write them into a copy of `tools/sample_ground_truth.json`.
   Record marker size, height and orientation in your report.
3. Hold the phone upright, never pointing at the floor.
4. Experiments: **Simple path** (L or rectangle) · **Marker-loss path** (a stretch with no marker visible; note the duration) ·
   **Closed loop** (return to start, re-observe early markers) · **Repeat run** (Run 1 → Save → `LOAD MAP (RELOC)` → start Run 2
   from the *same spot and direction*) · **Difficult condition** (dim light / fast motion / partial occlusion).
   For each, record once in `SLAM: VIO+ArUco` mode (the VIO-only baseline is exported in the same file).
5. Tap **JSON**, copy the file to the PC, then:

```
pip install -r requirements.txt
python3 tools/evaluate_slam.py ie415_slam_YYYYMMDD_HHMMSS.json --gt my_ground_truth.json
python3 tools/imu_analysis.py  ie415_slam_YYYYMMDD_HHMMSS.json --plot     # IMU/camera sync check
python3 run_demo.py --replay ie415_slam_YYYYMMDD_HHMMSS.json --gt my_ground_truth.json
```

Put your real results in `results/` and fill in section 6 below.

## 5. Live-demo fallback (no phone needed)

```
python3 run_demo.py --replay datasets/synthetic/SYNTHETIC_3_closed_loop.json --gt datasets/synthetic/SYNTHETIC_3_closed_loop_gt.json
python3 tools/imu_analysis.py datasets/synthetic/SYNTHETIC_3_closed_loop.json
bash sim/run_sim.sh            # re-runs the optimiser itself on simulated walks (needs a JDK or a JRE with jdk.compiler)
```

## 6. Results

### 6a. Real room experiments
*To be filled in with the team's own recordings (see section 4).* Real data was not available when this README was written.

### 6b. Synthetic validation of the optimiser (simulated — not a substitute for 6a)
`sim/SlamSimulation.java` simulates a walker with a known true path, a drifting VIO (scale error, heading bias) and noisy marker
detections, and drives the **same `SlamGraphOptimizer.java` that ships in the app**. Because the truth is known, errors are exact.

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

**How to read this table (what the simulation shows, and what it does not):**
- **Closed loop and long runs are where markers help.** Re-observing early markers cuts drift per metre from 0.0113 to 0.0062 m/m on one loop, and from 0.0077 to 0.0022 m/m over three laps. Raw VIO error keeps growing with distance; with markers it stays bounded.
- **Repeat run:** relocalisation succeeded in every trial. The comparison is against an *unregistered* baseline, so the gain is mostly the map registration itself.
- **Marker-loss path:** the trajectory continues through the longest gap (about 10 s) with no marker visible and no jump.
- **Short, one-way paths (Experiment 1):** no benefit. Nothing is re-observed, so nothing constrains drift. This is expected, not a bug.
- **Difficult condition (Experiment 5):** no benefit — slightly worse on average. Sparse markers, 30 % dropped detections and 4 % outliers leave too little information. Report this honestly.
- Marker position error (about 0.1 m) is limited by single-view PnP noise at 3–4 m range.
- Solve time is measured on a PC. A phone is several times slower; the solve is bounded to 120 keyframes.

Figures: `results/synthetic/` (trajectory comparison per experiment, and the IMU/camera sync plot).
Raw tables: `datasets/synthetic/synthetic_validation.csv`. Reproduce with `bash sim/run_sim.sh`.


## 7. Known limitations (state these openly)

- The estimator is **ARCore VIO + a 2-D pose graph**; height is not corrected. The raw IMU is logged and checked for synchronisation but is **not** a separate input to the estimator (ARCore already fuses it).
- Marker orientation is stored but not used as a constraint; heading is corrected indirectly through position constraints.
- Markers only help when they are **re-observed** or when a saved map is loaded. On short paths with no revisit, they cannot reduce error (see Experiment 1).
- With sparse markers, strong noise and outliers the optimiser can be no better than raw VIO (Experiment 5).
- Ground-truth error in `evaluate_slam.py` is cross-track distance to the true polyline, not time-matched error.
- Relocalisation assumes the second run starts roughly at the same spot and heading as the first.
- Runtime numbers in 6b are from a PC; phone solves are slower (the solve is bounded to 120 keyframes).
