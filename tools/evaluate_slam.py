#!/usr/bin/env python3
"""
IE415 Quantitative Evaluation Script for StrideSense Visual-Inertial ArUco SLAM.

Computes all Section 9 metrics from exported `ie415_*.json` session files:
- Total path length (Raw VIO Baseline vs VIO + ArUco SLAM)
- Closed-loop endpoint drift (m) and drift per metre travelled (m/m)
- Translational trajectory error (RMSE, mean, max) when ground-truth waypoints are provided
- Loop-closure residual before & after SE(2) pose-graph optimization
- Marker position & orientation error vs surveyed room ground truth
- Relocalization time (ms) and relocalization error (m) for Repeat Runs (Exp 4)
- Marker detection success rate (%) and average runtime FPS
- Generates comparison plots (trajectory_comparison.png)

Usage:
    python3 tools/evaluate_slam.py path/to/ie415_slam_*.json
    python3 tools/evaluate_slam.py path/to/ie415_slam_*.json --gt tools/sample_ground_truth.json
"""

import argparse
import json
import math
import os
import sys

try:
    import matplotlib.pyplot as plt
    HAS_MPL = True
except ImportError:
    HAS_MPL = False


def path_length(xs, ys):
    total = 0.0
    for i in range(1, len(xs)):
        total += math.hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1])
    return total


def endpoint_drift(xs, ys):
    if len(xs) < 2:
        return 0.0
    return math.hypot(xs[-1] - xs[0], ys[-1] - ys[0])


def dist_point_to_segment(px, py, ax, ay, bx, by):
    vx, vy = bx - ax, by - ay
    wx, wy = px - ax, py - ay
    c1 = wx * vx + wy * vy
    if c1 <= 0:
        return math.hypot(px - ax, py - ay)
    c2 = vx * vx + vy * vy
    if c2 <= c1:
        return math.hypot(px - bx, py - by)
    b = c1 / c2
    return math.hypot(px - (ax + b * vx), py - (ay + b * vy))


def trajectory_to_polyline_errors(xs, ys, gt_poly):
    errs = []
    for x, y in zip(xs, ys):
        best = float("inf")
        for i in range(len(gt_poly) - 1):
            ax, ay = gt_poly[i]
            bx, by = gt_poly[i + 1]
            d = dist_point_to_segment(x, y, ax, ay, bx, by)
            if d < best:
                best = d
        errs.append(best)
    if not errs:
        return 0.0, 0.0, 0.0
    rmse = math.sqrt(sum(e * e for e in errs) / len(errs))
    return rmse, sum(errs) / len(errs), max(errs)


def evaluate(session_path, gt_path=None, out_dir=None):
    with open(session_path, "r", encoding="utf-8") as f:
        data = json.load(f)

    pts = data.get("points", [])
    markers = data.get("markers", [])
    slam_x = [p["xMeters"] for p in pts]
    slam_y = [p["yMeters"] for p in pts]
    raw_x = [p.get("rawXMeters", p["xMeters"]) for p in pts]
    raw_y = [p.get("rawYMeters", p["yMeters"]) for p in pts]

    slam_dist = path_length(slam_x, slam_y)
    raw_dist = path_length(raw_x, raw_y)
    slam_end = endpoint_drift(slam_x, slam_y)
    raw_end = endpoint_drift(raw_x, raw_y)
    slam_dpm = slam_end / slam_dist if slam_dist > 1e-6 else 0.0
    raw_dpm = raw_end / raw_dist if raw_dist > 1e-6 else 0.0

    print("=" * 64)
    print(f"IE415 SLAM EVALUATION REPORT: {os.path.basename(session_path)}")
    print("=" * 64)
    if data.get("synthetic"):
        print("*** SYNTHETIC (simulated) SESSION - algorithm validation only, not a real experiment ***")
    print(f"Tracking Mode              : {data.get('trackingMode', 'unknown')}")
    print(f"Duration                   : {data.get('durationMs', 0) / 1000.0:.2f} s  ({len(pts)} keyframes)")
    print(f"Synchronized IMU Samples   : {data.get('imuSampleCount', len(data.get('imuSamples', [])))}")
    print(f"Average Processing Rate    : {data.get('avgFps', 0.0):.1f} FPS")
    print(f"Marker Detection Rate      : {data.get('markerDetectionRatePct', 0.0):.1f}% "
          f"({data.get('framesWithMarkers', 0)}/{data.get('framesProcessed', 0)} frames)")
    print("-" * 64)
    print(f"{'Metric':<32} {'Raw VIO Base':>14} {'VIO + ArUco':>14}")
    print("-" * 64)
    print(f"{'Total Path Length (m)':<32} {raw_dist:>14.3f} {slam_dist:>14.3f}")
    print(f"{'Closed-Loop Endpoint Drift (m)':<32} {raw_end:>14.3f} {slam_end:>14.3f}")
    print(f"{'Drift per Metre (m/m)':<32} {raw_dpm:>14.4f} {slam_dpm:>14.4f}")
    print("(Endpoint drift and drift/m are only meaningful for paths that end where they started.)")
    print("-" * 64)
    print(f"Loop Closures Triggered    : {data.get('loopClosureCount', 0)}")
    print(f"Last LC Residual Before    : {data.get('lastResidualBeforeM', 0.0):.4f} m")
    print(f"Last LC Residual After     : {data.get('lastResidualAfterM', 0.0):.4f} m")
    if data.get("relocalizationMode", False):
        print(f"Relocalized (Repeat Run)   : {data.get('relocalized', False)}")
        print(f"Relocalization Time        : {data.get('relocalizationTimeMs', -1)} ms")
        print(f"Relocalization Error       : {data.get('relocalizationErrorM', 0.0):.4f} m")

    gt = None
    if gt_path:
        with open(gt_path, "r", encoding="utf-8") as f:
            gt = json.load(f)
        gt_poly = gt.get("path_waypoints_m", [])
        if len(gt_poly) >= 2:
            r_rmse, r_mean, r_max = trajectory_to_polyline_errors(raw_x, raw_y, gt_poly)
            s_rmse, s_mean, s_max = trajectory_to_polyline_errors(slam_x, slam_y, gt_poly)
            print("-" * 64)
            print(f"{'GT Path Error RMSE (m)':<32} {r_rmse:>14.3f} {s_rmse:>14.3f}")
            print(f"{'GT Path Error Mean (m)':<32} {r_mean:>14.3f} {s_mean:>14.3f}")
            print(f"{'GT Path Error Max (m)':<32} {r_max:>14.3f} {s_max:>14.3f}")
            print("(Error = distance to the nearest point of the true polyline, i.e. cross-track error; it ignores")
            print(" along-track error. For a time-matched error use ground-truth positions sampled at known times.)")

        gt_markers = {int(k): v for k, v in gt.get("markers_m", {}).items()}
        if gt_markers and markers:
            pos_errs = []
            print("-" * 64)
            print("Marker Position Errors vs Ground Truth:")
            for m in markers:
                mid = m.get("markerId", -1)
                if mid in gt_markers:
                    gx, gy = gt_markers[mid]["x"], gt_markers[mid]["y"]
                    err = math.hypot(m["xMeters"] - gx, m["yMeters"] - gy)
                    pos_errs.append(err)
                    print(f"  AR-{mid}: est=({m['xMeters']:.2f}, {m['yMeters']:.2f}) "
                          f"gt=({gx:.2f}, {gy:.2f}) -> err={err:.3f} m")
            if pos_errs:
                print(f"Mean Marker Position Error : {sum(pos_errs)/len(pos_errs):.3f} m")
    print("=" * 64)

    if HAS_MPL and pts:
        save_dir = out_dir or os.path.dirname(os.path.abspath(session_path))
        fig, ax = plt.subplots(figsize=(7.5, 6.5))
        ax.plot(raw_x, raw_y, "--", color="#64748b", linewidth=1.8, label="Raw VIO Baseline")
        ax.plot(slam_x, slam_y, "-", color="#0d9488", linewidth=2.4, label="VIO + ArUco SLAM")
        ax.scatter([slam_x[0]], [slam_y[0]], c="#2563eb", s=70, zorder=5, label="Start")
        ax.scatter([slam_x[-1]], [slam_y[-1]], c="#dc2626", s=60, marker="x", zorder=5, label="SLAM End")

        if gt and len(gt.get("path_waypoints_m", [])) >= 2:
            gx = [p[0] for p in gt["path_waypoints_m"]]
            gy = [p[1] for p in gt["path_waypoints_m"]]
            ax.plot(gx, gy, ":", color="#111827", linewidth=1.6, label="Ground Truth Path")

        for m in markers:
            ax.scatter([m["xMeters"]], [m["yMeters"]], c="#d97706", s=65, marker="s", zorder=6)
            ax.annotate(m["name"], (m["xMeters"], m["yMeters"]), xytext=(5, 5),
                        textcoords="offset points", fontsize=8.5, fontweight="bold")

        ax.set_title("IE415 Indoor SLAM: Raw VIO Baseline vs VIO + ArUco Pose-Graph")
        ax.set_xlabel("X (metres)")
        ax.set_ylabel("Y (metres)")
        ax.axis("equal")
        ax.grid(True, linestyle="--", alpha=0.35)
        ax.legend(loc="best", fontsize=8.5)
        out_png = os.path.join(save_dir, "trajectory_comparison.png")
        plt.tight_layout()
        plt.savefig(out_png, dpi=180)
        plt.close(fig)
        print(f"Saved plot: {out_png}")


def main():
    parser = argparse.ArgumentParser(description="Evaluate StrideSense IE415 SLAM JSON session")
    parser.add_argument("session_json", help="Path to exported ie415_*.json file")
    parser.add_argument("--gt", dest="gt_json", default=None, help="Optional ground-truth JSON file")
    parser.add_argument("--out", dest="out_dir", default=None, help="Directory to save plots")
    args = parser.parse_args()
    evaluate(args.session_json, args.gt_json, args.out_dir)


if __name__ == "__main__":
    main()
