# StrideSense IE415 — Visual–Inertial SLAM with OpenCV ArUco Fiducial Anchors

Upgraded Android Studio (Java) project implementing **Architecture A (Mobile System)** for **IE415: Control of Autonomous Systems**.

## What Was Upgraded for IE415
1. **OpenCV 4.12.0 ArUco Detection & 6-DoF PnP (`ArucoTracker.java`)**:
   - Uses official Maven Central `org.opencv:opencv:4.12.0` (`OpenCVLoader.initLocal()`, `Objdetect.DICT_4X4_50`).
   - Detects 10 printable ArUco markers (`IDs 0–9`, 120 mm square) from ARCore's CPU YUV camera image and estimates camera-to-marker pose $^{C_k}T_{M_i}$ using `Calib3d.solvePnP(..., SOLVEPNP_IPPE_SQUARE)`.
   - Converts OpenCV camera coordinates ($+X$ right, $+Y$ down, $+Z$ forward) to ARCore camera coordinates ($+X$ right, $+Y$ up, $-Z$ forward) via $R_{\text{ar}\leftarrow\text{cv}} = \text{diag}(1, -1, -1)$, and rejects noisy detections with reprojection error $> 4.5\text{ px}$.
2. **Camera Calibration (`CameraCalibration.java` + `tools/calibrate_camera.py`)**:
   - Uses ARCore factory `CameraIntrinsics` by default, or custom OpenCV chessboard calibration parameters $(f_x, f_y, c_x, c_y, k_1, k_2)$ entered via the **CAMERA CAL** button.
3. **Synchronized Raw IMU Logging (`ImuLogger.java`)**:
   - Logs hardware-timestamped (`CLOCK_MONOTONIC` ns) Accelerometer and Gyroscope streams synchronized with ARCore camera frame timestamps.
4. **2D SE(2) Pose-Graph Loop Closure & Repeat-Run Relocalization (`SlamGraphOptimizer.java`)**:
   - Jointly optimizes platform keyframes $X_k$ and ArUco landmarks $L_i$ on marker re-observation, reporting pre/post loop-closure residual (m).
   - **LOAD MAP (RELOC)** loads a previously saved session's ArUco map as fixed anchors `[A]` and relocalizes a new run on first marker sighting, recording relocalization time (ms) and error (m).
5. **Baseline Mode & Outlier Jump Fix (`MainActivity.java`, `TrajectoryView.java`)**:
   - Toggle between **`SLAM: VIO+ArUco`** and **`BASE: VIO ONLY`**. In SLAM mode, both the raw VIO baseline (dashed) and ArUco-corrected trajectory (mint) are drawn live and exported together.
   - Fixes the single-frame velocity-spike bug and warns when the phone is tilted straight down at the floor (`pitch < -55°`).
6. **Quantitative Evaluation (`tools/evaluate_slam.py`)**:
   - Computes all Section 9 metrics (path length, closed-loop endpoint drift, drift/m, ground-truth RMSE, loop-closure residual, marker pose error, relocalization error/time, detection rate, FPS) and generates comparison plots.

## Build APK in Android Studio
1. Extract the ZIP to a clean folder (e.g., `C:\Users\YourName\AndroidStudioProjects\StrideSenseIE415`).
2. Open the folder in Android Studio and let Gradle sync (downloads `com.google.ar:core:1.56.0` and `org.opencv:opencv:4.12.0` from Maven Central).
3. Go to **Build > Build Bundle(s) / APK(s) > Build APK(s)** (or run `.\gradlew.bat assembleDebug`).
4. Install `app\build\outputs\apk\debug\app-debug.apk` onto your ARCore-supported Android phone.

## Running the 5 IE415 Experiments
1. Print **`PRINT-ARUCO-10-MARKERS-A4.pdf`** on A4 at **100% / Actual Size** (verify the 100 mm scale bar with a ruler; each black ArUco square must be **120 mm**).
2. Tape 6–10 markers flat on room walls at chest/eye height (1.2–1.6 m) and measure their coordinates for ground truth.
3. Hold the phone **upright facing walls and markers** (never straight down at the floor).
4. Run **Simple path**, **Marker-loss path**, **Closed-loop path**, **Repeat run** (Save Run 1 -> tap **LOAD MAP (RELOC)** -> Start Run 2), and **Difficult condition** (dim light / fast motion / partial occlusion).
5. Tap **JSON** to export each run, copy to your laptop, and run:
   ```bash
   python3 tools/evaluate_slam.py ie415_slam_YYYYMMDD_HHMMSS.json --gt tools/sample_ground_truth.json
   ```
