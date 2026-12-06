#!/usr/bin/env python3
"""
IE415 - IMU / camera synchronisation and consistency check for exported StrideSense sessions.

Why: the handout requires timestamping and synchronisation of camera and IMU streams. ARCore fuses the
IMU internally, so this tool *verifies* alignment of the separately logged raw IMU with the camera-derived
motion instead of just asserting it.

Method
  1. Gravity direction g_hat = normalised low-pass accelerometer.
  2. Yaw rate from the gyroscope  w_yaw(t) = omega(t) . g_hat   (rotation about the vertical axis).
  3. Yaw rate from the camera/VIO trajectory = d(unwrapped yaw)/dt from the exported `points`.
  4. Cross-correlate the two over lags in [-0.5, +0.5] s. The lag that maximises |correlation| is the
     estimated clock offset (t_imu - t_camera) for the same physical motion. The sign of the correlation
     only tells which way the device axes / yaw convention are oriented.
  5. Report sampling statistics (rate, jitter, gaps) and the consistency after removing the offset.

Usage:  python3 tools/imu_analysis.py path/to/ie415_slam_*.json [--plot]
Needs a run that contains some turning (a straight walk has almost no yaw rate to correlate).
"""
import argparse
import json
import math
import os
import sys

import numpy as np


def moving_average(x, n):
    n = max(1, int(n))
    if n == 1:
        return x
    k = np.ones(n) / n
    return np.convolve(x, k, mode="same")


def sampling_stats(t):
    if len(t) < 3:
        return dict(rate=0.0, jitter_ms=0.0, max_gap_ms=0.0, n=len(t))
    dt = np.diff(t)
    return dict(rate=1.0 / float(np.median(dt)), jitter_ms=1000.0 * float(np.std(dt)),
                max_gap_ms=1000.0 * float(np.max(dt)), n=len(t))


def analyse(path, plot=False):
    with open(path, "r", encoding="utf-8") as f:
        d = json.load(f)
    imu = d.get("imuSamples", [])
    pts = d.get("points", [])
    if not imu or len(pts) < 5:
        print("[ERROR] session has no IMU samples or too few trajectory points")
        return None

    acc = [(s["timestampNs"] * 1e-9, s["x"], s["y"], s["z"]) for s in imu if s.get("type") == "ACC"]
    gyr = [(s["timestampNs"] * 1e-9, s["x"], s["y"], s["z"]) for s in imu if s.get("type") == "GYRO"]
    if len(acc) < 20 or len(gyr) < 20:
        print("[ERROR] need both accelerometer and gyroscope samples")
        return None
    acc = np.array(acc); gyr = np.array(gyr)
    st_a, st_g = sampling_stats(acc[:, 0]), sampling_stats(gyr[:, 0])

    # common 100 Hz grid on the gyro timeline
    t0 = max(gyr[0, 0], acc[0, 0]); t1 = min(gyr[-1, 0], acc[-1, 0])
    grid = np.arange(t0, t1, 0.01)
    g_i = np.stack([np.interp(grid, gyr[:, 0], gyr[:, k]) for k in (1, 2, 3)], axis=1)
    a_i = np.stack([np.interp(grid, acc[:, 0], acc[:, k]) for k in (1, 2, 3)], axis=1)
    a_lp = np.stack([moving_average(a_i[:, k], 50) for k in range(3)], axis=1)       # 0.5 s low-pass
    g_hat = a_lp / np.maximum(np.linalg.norm(a_lp, axis=1, keepdims=True), 1e-6)
    w_yaw = np.sum(g_i * g_hat, axis=1)
    w_yaw = moving_average(w_yaw, 20)                                                # 0.2 s smoothing

    # camera / VIO yaw rate on the same clock
    tc = np.array([p["timestampNs"] * 1e-9 for p in pts])
    yaw = np.unwrap(np.array([p["yawRad"] for p in pts]))
    keep = np.concatenate([[True], np.diff(tc) > 1e-4])
    tc, yaw = tc[keep], yaw[keep]
    yaw_i = np.interp(grid, tc, yaw)
    w_vio = np.gradient(yaw_i, grid)
    w_vio = moving_average(w_vio, 30)                                                # 0.3 s smoothing (frames are ~10 Hz)

    # restrict to the span covered by the camera and drop edges affected by smoothing
    inside = (grid >= tc[0] + 0.3) & (grid <= tc[-1] - 0.3)
    ts_idx = np.where(inside)[0]
    if len(ts_idx) < 200 or np.std(w_vio[ts_idx]) < 0.02:
        print("[WARN] almost no turning in this session - synchronisation cannot be estimated. Record a path with turns.")
        return dict(offset_s=None)

    best = (-1.0, 0, 0.0)
    lags = np.arange(-50, 51)    # 10 ms steps -> +/-0.5 s
    corrs = []
    for L in lags:
        a = w_vio[ts_idx]
        idx = ts_idx + L
        ok = (idx >= 0) & (idx < len(grid))
        if ok.sum() < 150:
            corrs.append(0.0); continue
        b = w_yaw[idx[ok]]
        aa = a[ok]
        c = float(np.corrcoef(aa, b)[0, 1])
        corrs.append(c)
        if abs(c) > best[0]:
            best = (abs(c), int(L), c)
    corrs = np.array(corrs)
    k = int(np.argmax(np.abs(corrs)))
    off = lags[k] * 0.01
    if 0 < k < len(lags) - 1:     # parabolic refinement
        y0, y1, y2 = abs(corrs[k - 1]), abs(corrs[k]), abs(corrs[k + 1])
        den = (y0 - 2 * y1 + y2)
        if abs(den) > 1e-9:
            off += 0.01 * 0.5 * (y0 - y2) / den
    peak = float(corrs[k])

    # scale factor & residual after alignment
    L = int(round(off / 0.01))
    idx = ts_idx + L
    ok = (idx >= 0) & (idx < len(grid))
    a = w_vio[ts_idx][ok]; b = w_yaw[idx[ok]]
    scale = float(np.dot(a, b) / max(np.dot(b, b), 1e-9))
    resid = float(np.sqrt(np.mean((a - scale * b) ** 2)))

    print("=" * 66)
    print(f"IMU / CAMERA SYNCHRONISATION REPORT: {os.path.basename(path)}")
    print("=" * 66)
    print(f"Accelerometer : {st_a['n']} samples, ~{st_a['rate']:.1f} Hz, jitter {st_a['jitter_ms']:.2f} ms, max gap {st_a['max_gap_ms']:.1f} ms")
    print(f"Gyroscope     : {st_g['n']} samples, ~{st_g['rate']:.1f} Hz, jitter {st_g['jitter_ms']:.2f} ms, max gap {st_g['max_gap_ms']:.1f} ms")
    print(f"Gravity check : mean |accel| = {np.mean(np.linalg.norm(a_i, axis=1)):.2f} m/s^2 (expect about 9.8 when handheld)")
    print("-" * 66)
    print(f"Estimated clock offset (t_imu - t_camera) : {off * 1000:+.0f} ms")
    print(f"Peak |correlation| of yaw rates           : {abs(peak):.3f}  ({'same' if peak > 0 else 'opposite'} sign convention)")
    print(f"Yaw-rate agreement after alignment        : residual RMS {math.degrees(resid):.2f} deg/s (scale {abs(scale):.2f})")
    quality = "good" if abs(peak) > 0.8 else ("fair" if abs(peak) > 0.5 else "poor - too little turning or noisy tracking")
    print(f"Verdict                                   : {quality}")
    print("=" * 66)

    if plot:
        try:
            import matplotlib.pyplot as plt
            fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9, 6))
            tt = grid[ts_idx] - grid[0]
            ax1.plot(tt, w_vio[ts_idx], label="camera/VIO yaw rate")
            ax1.plot(tt, np.sign(peak) * w_yaw[ts_idx], "--", label="gyro yaw rate (no offset removed)")
            ax1.set_ylabel("rad/s"); ax1.legend(); ax1.set_title("Before alignment")
            ax2.plot(tt, w_vio[ts_idx], label="camera/VIO yaw rate")
            ax2.plot(tt, np.sign(peak) * scale * np.sign(peak) * w_yaw[np.clip(ts_idx + L, 0, len(grid) - 1)], "--", label=f"gyro shifted by {off*1000:+.0f} ms")
            ax2.set_xlabel("time (s)"); ax2.set_ylabel("rad/s"); ax2.legend(); ax2.set_title("After alignment")
            plt.tight_layout()
            out = os.path.splitext(path)[0] + "_imu_sync.png"
            plt.savefig(out, dpi=150); plt.close(fig)
            print(f"Saved plot: {out}")
        except ImportError:
            print("[WARN] matplotlib not installed; skipping plot")
    return dict(offset_s=off, corr=peak, scale=scale, resid=resid, acc=st_a, gyro=st_g)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="IMU/camera sync check for StrideSense sessions")
    ap.add_argument("session_json")
    ap.add_argument("--plot", action="store_true")
    args = ap.parse_args()
    r = analyse(args.session_json, args.plot)
    sys.exit(0 if r is not None else 1)
