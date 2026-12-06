# IE415 viva preparation — likely questions and honest answers

## Before you present (checklist)
1. `git clone` the repo into an empty folder, open in Android Studio, sync, run on your phone. Fix anything that breaks.
2. Record the five real experiments and add the results to `results/` and README section 6a. **Do this; the simulated results do not replace it.**
3. Run `python3 tools/calibrate_camera.py` once with a printed chessboard, enter the values with CAMERA CAL, and note the RMS error.
4. Keep the APK (GitHub Release), a screen recording of a full run, and `datasets/synthetic/` ready as fallbacks.

## Questions you should expect

**Did you write the VIO?** No. ARCore provides the visual–inertial odometry. We wrote the marker measurement model, landmark
mapping, the pose-graph optimiser, relocalisation, logging, UI and evaluation. (The handout allows ARCore, but warns that plotting
markers on top of an ARCore trajectory is not enough — our markers feed back into the trajectory through the optimiser.)

**What is the state and what are the measurements?** Keyframe poses (x, y, yaw) and landmark positions (x, y). Measurements:
odometry increments between keyframes (from VIO) and marker positions in the platform frame from PnP. The full VIO state
(position, velocity, orientation, biases) lives inside ARCore.

**Write the marker equations.** `W_T_Ck = W_T_Mi · (Ck_T_Mi)^-1` constrains the camera when the marker pose is known;
`W_T_Mi = W_T_Ck · Ck_T_Mi` initialises a new marker. In the graph: `r = R(θk)^T (Li − tk) − zki`.

**Why a pose graph and not an EKF?** Loop closure changes the past. A graph re-optimises all poses and landmarks together,
and an EKF would need a smoothing step to do the same. (An EKF camera–IMU–marker fusion is listed as an extension in the handout.)

**Why Levenberg–Marquardt and Huber?** LM is robust to a poor initial guess; Huber limits the effect of false detections (the
simulation includes 1–4 % outliers).

**How do markers change observability and drift?** VIO has unobservable global position and yaw, so error grows with distance.
A marker seen twice constrains the relative pose between two moments and removes the accumulated error between them; a saved map
anchors the global frame. A marker seen once and never again adds no constraint (Experiment 1).

**How did you verify the optimiser?** On a PC, with the same Java file as the app. Known truth, simulated drift and noise:
perfect inputs give zero error (no corruption); drift per metre drops with loops and long runs; short or sparse runs do not improve.
All of that is in README section 6b and is labelled **simulated**.

**Where does it fail?** Sparse markers, many false detections or missed detections (Experiment 5); no re-observation; phone
pointed at the floor; very close or very oblique markers; relocalisation if the second run starts far from the first start.

**How is IMU/camera synchronisation handled?** Both streams carry hardware timestamps on the same clock. `tools/imu_analysis.py`
estimates the clock offset by cross-correlating gyro yaw rate with camera yaw rate (it recovered a 40 ms offset in simulation).
The raw IMU is logged for analysis; ARCore does the fusion internally.

**Camera calibration?** ARCore factory intrinsics by default; our chessboard calibration with OpenCV is available and should be
run once and reported (RMS reprojection error).

**What is "relocalisation error"?** The offset that was corrected when the saved map was first seen. For true accuracy, compare
the second run's trajectory and markers against the surveyed ground truth.

**Runtime?** The solve is bounded to 120 keyframes, a few tens of ms on a PC in simulation; on a phone it is slower. Report the FPS
the app shows and the desktop numbers separately.

## Things not to claim
- "100 % accurate", or that the simulation is a real experiment.
- That the IMU is an input to our estimator.
- That the map is 3-D (it is 2-D; height is logged separately).
