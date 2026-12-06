#!/usr/bin/env python3
"""
StrideSense IE415 — Live Viva Runner & Offline SLAM Replay Dashboard
====================================================================
Zero-Android-Studio runner for IE415: Visual-Inertial SLAM with Fiducial Landmark Anchors.

Modes:
  1. Dataset Replay & Quantitative Evaluation (Default / --replay):
       python run_demo.py --replay datasets/ie415_slam_*.json --gt tools/sample_ground_truth.json
       python run_demo.py --replay datasets/ie415_slam_*.json --animate

     Loads a session JSON exported by the app (the optimisation already ran on the phone), compares the
     Raw VIO Baseline against the VIO + ArUco SLAM trajectory stored in the file, prints the Section 9
     metrics, and generates a 2-panel evaluation figure (ie415_slam_dashboard.png).
     To re-run the optimiser itself on a PC, use sim/run_sim.sh (simulated walks).

  2. Live Webcam ArUco 6-DoF Pose Estimation (--webcam):
       python run_demo.py --webcam --marker-mm 120

     Opens any laptop webcam, detects printed DICT_4X4_50 ArUco markers (IDs 0-9),
     computes 6-DoF camera-to-marker pose C_T_M via SOLVEPNP_IPPE_SQUARE, draws 3D axes,
     distance, reprojection RMSE (px), and a live mini top-down radar view.
     Press 's' to save a screenshot, 'q' or ESC to quit.
"""

import argparse
import glob
import json
import math
import os
import sys
import time

import numpy as np

try:
    import cv2
    HAS_CV2 = True
except ImportError:
    HAS_CV2 = False

try:
    import matplotlib.pyplot as plt
    HAS_MPL = True
except ImportError:
    HAS_MPL = False


# =============================================================================
# 1. DATASET REPLAY + EVALUATION (reads the trajectories/markers exported by the app)
# =============================================================================

def normalize_angle(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def path_length(xs, ys) -> float:
    return sum(math.hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1]) for i in range(1, len(xs)))


def endpoint_drift(xs, ys) -> float:
    if len(xs) < 2:
        return 0.0
    return math.hypot(xs[-1] - xs[0], ys[-1] - ys[0])


def dist_point_to_segment(px, py, ax, ay, bx, by) -> float:
    vx, vy = bx - ax, by - ay
    wx, wy = px - ax, py - ay
    c1 = wx * vx + wy * vy
    if c1 <= 0.0:
        return math.hypot(px - ax, py - ay)
    c2 = vx * vx + vy * vy
    if c2 <= c1:
        return math.hypot(px - bx, py - by)
    b = c1 / c2
    return math.hypot(px - (ax + b * vx), py - (ay + b * vy))


def polyline_errors(xs, ys, gt_poly):
    errs = []
    for x, y in zip(xs, ys):
        best = min(
            dist_point_to_segment(x, y, gt_poly[i][0], gt_poly[i][1], gt_poly[i + 1][0], gt_poly[i + 1][1])
            for i in range(len(gt_poly) - 1)
        )
        errs.append(best)
    if not errs:
        return 0.0, 0.0, 0.0, []
    rmse = math.sqrt(sum(e * e for e in errs) / len(errs))
    return rmse, sum(errs) / len(errs), max(errs), errs


def compute_imu_summary(imu_samples):
    if not imu_samples:
        return 0, 0, 0.0
    acc = sum(1 for s in imu_samples if s.get("type") == "ACC")
    gyro = sum(1 for s in imu_samples if s.get("type") == "GYRO")
    ts = [s.get("timestampNs", 0) for s in imu_samples if s.get("timestampNs", 0) > 0]
    rate_hz = 0.0
    if len(ts) >= 2:
        dt_s = (max(ts) - min(ts)) / 1e9
        if dt_s > 0.05:
            rate_hz = len(ts) / dt_s
    return acc, gyro, rate_hz


def run_replay(session_path: str, gt_path: str = None, out_dir: str = None, animate: bool = False):
    with open(session_path, "r", encoding="utf-8") as f:
        data = json.load(f)

    pts = data.get("points", [])
    markers = data.get("markers", [])
    imu_samples = data.get("imuSamples", [])

    if not pts:
        print(f"[ERROR] No trajectory points found in {session_path}")
        return

    t_sec = [p.get("elapsedMs", 0) / 1000.0 for p in pts]
    slam_x = [p["xMeters"] for p in pts]
    slam_y = [p["yMeters"] for p in pts]
    raw_x = [p.get("rawXMeters", p["xMeters"]) for p in pts]
    raw_y = [p.get("rawYMeters", p["yMeters"]) for p in pts]
    alt_z = [p.get("zMeters", 0.0) for p in pts]

    slam_dist = path_length(slam_x, slam_y)
    raw_dist = path_length(raw_x, raw_y)
    slam_end = endpoint_drift(slam_x, slam_y)
    raw_end = endpoint_drift(raw_x, raw_y)
    slam_dpm = slam_end / slam_dist if slam_dist > 1e-6 else 0.0
    raw_dpm = raw_end / raw_dist if raw_dist > 1e-6 else 0.0
    drift_reduction_pct = (100.0 * (raw_end - slam_end) / raw_end) if raw_end > 1e-6 else 0.0
    acc_cnt, gyro_cnt, imu_hz = compute_imu_summary(imu_samples)

    # Print formatted viva report
    print("\n" + "=" * 70)
    print(f"  IE415 VISUAL-INERTIAL ARUCO SLAM — EVALUATION & REPLAY REPORT")
    print("=" * 70)
    print(f"  Session File            : {os.path.basename(session_path)}")
    if data.get("synthetic"):
        print("  *** SYNTHETIC (simulated) SESSION - validates the algorithm, not a real room experiment ***")
    print(f"  Tracking Mode           : {data.get('trackingMode', 'unknown')}")
    print(f"  Duration / Keyframes    : {data.get('durationMs', 0) / 1000.0:.2f} s  ({len(pts)} keyframes)")
    print(f"  Average Runtime Rate    : {data.get('avgFps', 0.0):.1f} FPS")
    print(f"  Synchronized IMU Log    : {data.get('imuSampleCount', len(imu_samples))} samples "
          f"(ACC={acc_cnt}, GYRO={gyro_cnt}, ~{imu_hz:.1f} Hz)")
    cal = data.get("cameraCalibration")
    if cal:
        print(f"  Camera Calibration      : {cal.get('source', 'N/A')} "
              f"(fx={cal.get('fx', 0):.1f}, fy={cal.get('fy', 0):.1f}, "
              f"marker={cal.get('markerSizeMeters', 0.12)*1000:.0f} mm)")
    print(f"  ArUco Detection Rate    : {data.get('markerDetectionRatePct', 0.0):.1f}% "
          f"({data.get('framesWithMarkers', 0)}/{data.get('framesProcessed', 0)} frames)")
    print(f"  Altitude Z Span         : {min(alt_z):.2f} m to {max(alt_z):.2f} m (separated from 2D map)")
    print("-" * 70)
    print(f"  {'Metric':<34} {'Raw VIO Base':>15} {'VIO + ArUco':>15}")
    print("-" * 70)
    print(f"  {'Total Path Length (m)':<34} {raw_dist:>15.3f} {slam_dist:>15.3f}")
    print(f"  {'Closed-Loop Endpoint Drift (m)':<34} {raw_end:>15.3f} {slam_end:>15.3f}")
    print(f"  {'Drift per Metre Travelled (m/m)':<34} {raw_dpm:>15.4f} {slam_dpm:>15.4f}")
    if raw_end > 1e-6:
        print(f"  {'Endpoint Drift Reduction':<34} {'':>15} {drift_reduction_pct:>14.1f}%")
    print("-" * 70)
    print(f"  Loop Closures Triggered : {data.get('loopClosureCount', 0)}")
    print(f"  Loop-Closure Residual   : {data.get('lastResidualBeforeM', 0.0):.4f} m -> "
          f"{data.get('lastResidualAfterM', 0.0):.4f} m")
    if data.get("relocalizationMode", False):
        print(f"  Repeat-Run Relocalized  : {data.get('relocalized', False)} "
              f"(time={data.get('relocalizationTimeMs', -1)} ms, "
              f"err={data.get('relocalizationErrorM', 0.0):.4f} m)")

    gt = None
    raw_errs, slam_errs = [], []
    r_rmse = s_rmse = None
    if gt_path and os.path.exists(gt_path):
        with open(gt_path, "r", encoding="utf-8") as f:
            gt = json.load(f)
        gt_poly = gt.get("path_waypoints_m", [])
        if len(gt_poly) >= 2:
            r_rmse, r_mean, r_max, raw_errs = polyline_errors(raw_x, raw_y, gt_poly)
            s_rmse, s_mean, s_max, slam_errs = polyline_errors(slam_x, slam_y, gt_poly)
            print("-" * 70)
            print(f"  {'Ground-Truth Path RMSE (m)':<34} {r_rmse:>15.3f} {s_rmse:>15.3f}")
            print(f"  {'Ground-Truth Path Mean Error (m)':<34} {r_mean:>15.3f} {s_mean:>15.3f}")
            print(f"  {'Ground-Truth Path Max Error (m)':<34} {r_max:>15.3f} {s_max:>15.3f}")

        gt_markers = {int(k): v for k, v in gt.get("markers_m", {}).items()}
        if gt_markers and markers:
            pos_errs = []
            print("-" * 70)
            print("  ArUco Marker Pose Errors vs. Surveyed Ground Truth:")
            for m in markers:
                mid = m.get("markerId", -1)
                if mid in gt_markers:
                    gx, gy = gt_markers[mid]["x"], gt_markers[mid]["y"]
                    err = math.hypot(m["xMeters"] - gx, m["yMeters"] - gy)
                    pos_errs.append(err)
                    print(f"    {m['name']:<6} est=({m['xMeters']:6.2f}, {m['yMeters']:6.2f})  "
                          f"gt=({gx:6.2f}, {gy:6.2f})  ->  err = {err:.3f} m")
            if pos_errs:
                print(f"  Mean Marker Position Error : {sum(pos_errs)/len(pos_errs):.3f} m")
    print("=" * 70 + "\n")

    if not HAS_MPL:
        print("[WARN] matplotlib not installed; skipping plot generation.")
        return

    # Save 2-panel publication-ready comparison dashboard
    save_dir = out_dir or os.path.dirname(os.path.abspath(session_path))
    os.makedirs(save_dir, exist_ok=True)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.0, 5.8))
    fig.patch.set_facecolor("#ffffff")

    # Left panel: 2D Room Map
    ax1.plot(raw_x, raw_y, "--", color="#64748b", linewidth=1.9, label="Raw VIO Baseline")
    ax1.plot(slam_x, slam_y, "-", color="#0d9488", linewidth=2.6, label="VIO + ArUco SLAM")
    ax1.scatter([slam_x[0]], [slam_y[0]], c="#2563eb", s=75, zorder=6, label="Start")
    ax1.scatter([slam_x[-1]], [slam_y[-1]], c="#dc2626", s=65, marker="x", linewidths=2.2, zorder=6, label="SLAM End")

    if gt and len(gt.get("path_waypoints_m", [])) >= 2:
        gx = [p[0] for p in gt["path_waypoints_m"]]
        gy = [p[1] for p in gt["path_waypoints_m"]]
        ax1.plot(gx, gy, ":", color="#111827", linewidth=1.7, label="Ground Truth Path")

    for m in markers:
        is_anchor = m.get("fixedAnchor", False)
        color = "#0284c7" if is_anchor else "#d97706"
        ax1.scatter([m["xMeters"]], [m["yMeters"]], c=color, s=70, marker="s", edgecolors="#111827", linewidths=0.7, zorder=7)
        ax1.annotate(m["name"] + (" [A]" if is_anchor else ""), (m["xMeters"], m["yMeters"]),
                     xytext=(5, 5), textcoords="offset points", fontsize=8.5, fontweight="bold", color="#1e293b")

    ax1.set_title("2D Room Map: Raw VIO vs. VIO + ArUco SLAM", fontsize=11.5, fontweight="bold", pad=10)
    ax1.set_xlabel("X (metres)")
    ax1.set_ylabel("Y (metres)")
    ax1.axis("equal")
    ax1.grid(True, linestyle="--", alpha=0.35)
    ax1.legend(loc="best", fontsize=8.5, framealpha=0.92)

    # Right panel: Error vs Time (if GT provided) OR Baseline-vs-SLAM Divergence Over Time
    if raw_errs and slam_errs:
        ax2.plot(t_sec, raw_errs, "--", color="#64748b", linewidth=1.9, label=f"Raw VIO Error (RMSE={r_rmse:.3f} m)")
        ax2.plot(t_sec, slam_errs, "-", color="#0d9488", linewidth=2.4, label=f"VIO + ArUco Error (RMSE={s_rmse:.3f} m)")
        ax2.fill_between(t_sec, slam_errs, raw_errs, color="#14b8a6", alpha=0.14)
        ax2.set_title("Translational Trajectory Error vs. Ground Truth", fontsize=11.5, fontweight="bold", pad=10)
        ax2.set_ylabel("Position Error (metres)")
    else:
        raw_from_start = [math.hypot(x - raw_x[0], y - raw_y[0]) for x, y in zip(raw_x, raw_y)]
        slam_from_start = [math.hypot(x - slam_x[0], y - slam_y[0]) for x, y in zip(slam_x, slam_y)]
        ax2.plot(t_sec, raw_from_start, "--", color="#64748b", linewidth=1.9, label=f"Raw VIO Dist from Start (end={raw_end:.2f} m)")
        ax2.plot(t_sec, slam_from_start, "-", color="#0d9488", linewidth=2.4, label=f"VIO + ArUco Dist from Start (end={slam_end:.2f} m)")
        ax2.set_title("Distance from Start Over Time (Closed-Loop Check)", fontsize=11.5, fontweight="bold", pad=10)
        ax2.set_ylabel("Distance from Origin (metres)")

    ax2.set_xlabel("Elapsed Time (seconds)")
    ax2.grid(True, linestyle="--", alpha=0.35)
    ax2.legend(loc="upper left", fontsize=8.5, framealpha=0.92)

    summary_box = (
        f"Loop Closures: {data.get('loopClosureCount', 0)}\n"
        f"LC Residual: {data.get('lastResidualBeforeM', 0.0):.3f}m -> {data.get('lastResidualAfterM', 0.0):.3f}m\n"
        f"Endpoint Drift: {raw_end:.2f}m -> {slam_end:.2f}m\n"
        f"ArUco Detect Rate: {data.get('markerDetectionRatePct', 0.0):.1f}%\n"
        f"Avg FPS: {data.get('avgFps', 0.0):.1f} | IMU: {data.get('imuSampleCount', len(imu_samples))} pts"
    )
    ax2.text(0.98, 0.04, summary_box, transform=ax2.transAxes, fontsize=8.5,
             va="bottom", ha="right", family="monospace",
             bbox=dict(boxstyle="round,pad=0.5", facecolor="#f8fafc", edgecolor="#cbd5e1"))

    plt.tight_layout()
    out_png = os.path.join(save_dir, "ie415_slam_dashboard.png")
    plt.savefig(out_png, dpi=180)
    print(f"Saved evaluation dashboard: {out_png}")

    if animate:
        plt.close(fig)
        run_live_animation(raw_x, raw_y, slam_x, slam_y, markers, gt)
    else:
        plt.close(fig)


def run_live_animation(raw_x, raw_y, slam_x, slam_y, markers, gt=None):
    """Step-by-step live playback of the recorded mobile trajectory for viva presentations."""
    plt.ion()
    fig, ax = plt.subplots(figsize=(7.5, 6.5))
    all_x = raw_x + slam_x + [m["xMeters"] for m in markers]
    all_y = raw_y + slam_y + [m["yMeters"] for m in markers]
    pad = 0.6
    ax.set_xlim(min(all_x) - pad, max(all_x) + pad)
    ax.set_ylim(min(all_y) - pad, max(all_y) + pad)
    ax.set_aspect("equal")
    ax.grid(True, linestyle="--", alpha=0.35)
    ax.set_title("IE415 Live Dataset Replay: Raw VIO vs. VIO + ArUco SLAM", fontweight="bold")
    ax.set_xlabel("X (metres)")
    ax.set_ylabel("Y (metres)")

    if gt and len(gt.get("path_waypoints_m", [])) >= 2:
        ax.plot([p[0] for p in gt["path_waypoints_m"]], [p[1] for p in gt["path_waypoints_m"]],
                ":", color="#111827", linewidth=1.5, label="Ground Truth")
    for m in markers:
        ax.scatter([m["xMeters"]], [m["yMeters"]], c="#d97706", s=65, marker="s", zorder=6)
        ax.annotate(m["name"], (m["xMeters"], m["yMeters"]), xytext=(4, 4), textcoords="offset points", fontsize=8.5)

    line_raw, = ax.plot([], [], "--", color="#64748b", linewidth=1.8, label="Raw VIO Baseline")
    line_slam, = ax.plot([], [], "-", color="#0d9488", linewidth=2.5, label="VIO + ArUco SLAM")
    dot_curr, = ax.plot([], [], "ro", markersize=7, label="Current Pose")
    ax.legend(loc="best", fontsize=8.5)

    step = max(1, len(slam_x) // 120)
    for i in range(1, len(slam_x) + 1, step):
        line_raw.set_data(raw_x[:i], raw_y[:i])
        line_slam.set_data(slam_x[:i], slam_y[:i])
        dot_curr.set_data([slam_x[i - 1]], [slam_y[i - 1]])
        fig.canvas.draw()
        fig.canvas.flush_events()
        time.sleep(0.03)

    line_raw.set_data(raw_x, raw_y)
    line_slam.set_data(slam_x, slam_y)
    dot_curr.set_data([slam_x[-1]], [slam_y[-1]])
    plt.ioff()
    print("Replay complete. Close the plot window to exit.")
    plt.show()


# =============================================================================
# 2. LIVE WEBCAM ARUCO 6-DoF PnP DEMO (No Android Studio needed on evaluator PC)
# =============================================================================

def run_webcam_demo(camera_idx: int = 0, marker_mm: float = 120.0):
    if not HAS_CV2:
        print("[ERROR] OpenCV is not installed. Run: pip install -r requirements.txt")
        sys.exit(1)

    cap = cv2.VideoCapture(camera_idx)
    if not cap.isOpened():
        print(f"[ERROR] Could not open webcam index {camera_idx}.")
        sys.exit(1)

    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    detector = cv2.aruco.ArucoDetector(aruco_dict, params)

    half = (marker_mm / 1000.0) * 0.5
    obj_pts = np.array([
        [-half,  half, 0.0],
        [ half,  half, 0.0],
        [ half, -half, 0.0],
        [-half, -half, 0.0],
    ], dtype=np.float32)

    print(f"Live ArUco PnP Webcam Demo started (DICT_4X4_50, marker={marker_mm:.0f} mm).")
    print("Hold any printed AR-0..AR-9 marker in front of the webcam.")
    print("Controls: [s] Save screenshot   [q / ESC] Quit")

    fps_t0 = time.time()
    fps_cnt = 0
    fps = 0.0
    total_frames = 0
    detected_frames = 0
    shot_idx = 1

    while True:
        ok, frame = cap.read()
        if not ok:
            break

        total_frames += 1
        fps_cnt += 1
        now = time.time()
        if now - fps_t0 >= 0.5:
            fps = fps_cnt / (now - fps_t0)
            fps_cnt = 0
            fps_t0 = now

        h, w = frame.shape[:2]
        # Approximate laptop webcam intrinsics (FOV ~62 deg) for live demo
        f_approx = 0.9 * w
        K = np.array([[f_approx, 0.0, w / 2.0],
                      [0.0, f_approx, h / 2.0],
                      [0.0, 0.0, 1.0]], dtype=np.float64)
        dist = np.zeros((5, 1), dtype=np.float64)

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = detector.detectMarkers(gray)

        # Mini top-down radar overlay (bottom-right)
        radar_size = 180
        radar = np.full((radar_size, radar_size, 3), (22, 28, 36), dtype=np.uint8)
        cx_r, cy_r = radar_size // 2, radar_size - 24
        cv2.circle(radar, (cx_r, cy_r), 5, (84, 226, 189), -1)
        cv2.putText(radar, "CAM", (cx_r - 14, cy_r + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (200, 210, 220), 1)
        for ring_m in (1.0, 2.0):
            r_px = int(ring_m * 55)
            cv2.circle(radar, (cx_r, cy_r), r_px, (55, 70, 85), 1)

        if ids is not None and len(ids) > 0:
            detected_frames += 1
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)

            for i, mid_arr in enumerate(ids):
                mid = int(mid_arr[0])
                img_pts = corners[i].reshape(4, 2).astype(np.float32)
                ok_pnp, rvec, tvec = cv2.solvePnP(
                    obj_pts, img_pts, K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE
                )
                if not ok_pnp:
                    continue

                tx, ty, tz = float(tvec[0, 0]), float(tvec[1, 0]), float(tvec[2, 0])
                dist_m = math.sqrt(tx * tx + ty * ty + tz * tz)
                proj, _ = cv2.projectPoints(obj_pts, rvec, tvec, K, dist)
                reproj_rmse = float(np.sqrt(np.mean(np.sum((proj.reshape(4, 2) - img_pts) ** 2, axis=1))))

                # Draw 3D coordinate axes on the marker
                cv2.drawFrameAxes(frame, K, dist, rvec, tvec, half * 1.1, 2)

                # Overlay pose text above marker
                top_pt = (int(img_pts[0][0]), max(22, int(img_pts[0][1]) - 10))
                label = f"AR-{mid} | d={dist_m:.2f}m | t=({tx:+.2f},{ty:+.2f},{tz:.2f})m | err={reproj_rmse:.1f}px"
                cv2.putText(frame, label, top_pt, cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 255, 220), 2, cv2.LINE_AA)

                # Plot marker in top-down radar (tx right, tz forward)
                mx = int(cx_r + tx * 55)
                my = int(cy_r - tz * 55)
                if 8 <= mx < radar_size - 8 and 8 <= my < radar_size - 8:
                    cv2.circle(radar, (mx, my), 5, (90, 193, 255), -1)
                    cv2.putText(radar, f"AR-{mid}", (mx + 6, my + 4),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 220, 130), 1)

        # HUD header bar
        det_pct = 100.0 * detected_frames / max(1, total_frames)
        cv2.rectangle(frame, (0, 0), (w, 36), (16, 22, 30), -1)
        hud = f"IE415 ArUco 6-DoF PnP (DICT_4X4_50, {marker_mm:.0f}mm) | {fps:.1f} FPS | Detect: {det_pct:.0f}% | [s]=Shot [q]=Quit"
        cv2.putText(frame, hud, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (240, 245, 250), 1, cv2.LINE_AA)

        # Blit radar onto bottom-right
        if h > radar_size + 46 and w > radar_size + 16:
            frame[h - radar_size - 10:h - 10, w - radar_size - 10:w - 10] = radar

        cv2.imshow("StrideSense IE415 — Live ArUco PnP Demo", frame)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):
            break
        elif key == ord("s"):
            out_img = f"viva_aruco_capture_{shot_idx}.png"
            cv2.imwrite(out_img, frame)
            print(f"Saved screenshot: {out_img}")
            shot_idx += 1

    cap.release()
    cv2.destroyAllWindows()


# =============================================================================
# 3. CLI ENTRYPOINT (Zero-argument safe for live viva!)
# =============================================================================

def find_default_dataset():
    for pattern in ("datasets/*.json", "data/*.json", "*.json"):
        matches = sorted(glob.glob(pattern))
        matches = [m for m in matches if "ground_truth" not in os.path.basename(m).lower()]
        if matches:
            return matches[-1]
    return None


def main():
    parser = argparse.ArgumentParser(
        description="StrideSense IE415 — Zero-Android-Studio Viva Runner (Replay + Live Webcam ArUco PnP)"
    )
    parser.add_argument("--replay", metavar="JSON_PATH", help="Replay & evaluate an exported ie415_*.json session")
    parser.add_argument("--gt", metavar="GT_JSON", default=None, help="Optional ground-truth room/marker JSON")
    parser.add_argument("--out", metavar="DIR", default=None, help="Output directory for evaluation plots")
    parser.add_argument("--animate", action="store_true", help="Show live step-by-step trajectory playback")
    parser.add_argument("--webcam", action="store_true", help="Run live webcam ArUco 6-DoF PnP demo")
    parser.add_argument("--camera", type=int, default=0, help="Webcam index for --webcam mode (default: 0)")
    parser.add_argument("--marker-mm", type=float, default=120.0, help="Printed ArUco marker side in mm (default: 120)")
    args = parser.parse_args()

    if args.webcam:
        run_webcam_demo(args.camera, args.marker_mm)
        return

    session_file = args.replay or find_default_dataset()
    if session_file:
        gt_file = args.gt
        if not gt_file and os.path.exists("tools/sample_ground_truth.json"):
            gt_file = "tools/sample_ground_truth.json"
        run_replay(session_file, gt_file, args.out, args.animate)
    else:
        print("No recorded JSON dataset found in datasets/ yet.")
        print("Options:")
        print("  1) Live webcam ArUco demo : python run_demo.py --webcam")
        print("  2) Replay phone dataset   : python run_demo.py --replay datasets/ie415_slam_YYYYMMDD.json")


if __name__ == "__main__":
    main()