#!/usr/bin/env python3
"""
OpenCV Chessboard Camera Calibration Helper for StrideSense IE415.
Take 12-20 photos of a 9x6 inner-corner chessboard (25 mm squares) with your phone camera,
then run:
    python3 tools/calibrate_camera.py "calib_photos/*.jpg" --cols 9 --rows 6 --square-mm 25
Enter the printed fx, fy, cx, cy, k1, k2 into the app's CAMERA CAL dialog.
"""

import argparse
import glob
import cv2
import numpy as np


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("images_glob", help="Glob pattern for chessboard images")
    parser.add_argument("--cols", type=int, default=9, help="Inner corners along width")
    parser.add_argument("--rows", type=int, default=6, help="Inner corners along height")
    parser.add_argument("--square-mm", type=float, default=25.0, help="Square size in mm")
    args = parser.parse_args()

    objp = np.zeros((args.rows * args.cols, 3), np.float32)
    objp[:, :2] = np.mgrid[0:args.cols, 0:args.rows].T.reshape(-1, 2) * (args.square_mm / 1000.0)
    objpoints, imgpoints = [], []
    img_shape = None

    files = sorted(glob.glob(args.images_glob))
    for path in files:
        img = cv2.imread(path)
        if img is None:
            continue
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        img_shape = gray.shape[::-1]
        ok, corners = cv2.findChessboardCorners(gray, (args.cols, args.rows), None)
        if ok:
            criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
            corners2 = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
            objpoints.append(objp)
            imgpoints.append(corners2)

    if len(objpoints) < 5:
        print(f"Only {len(objpoints)} valid chessboard views found. Need at least 5.")
        return

    rms, K, dist, _, _ = cv2.calibrateCamera(objpoints, imgpoints, img_shape, None, None)
    d = dist.ravel()
    print(f"Calibrated using {len(objpoints)}/{len(files)} images ({img_shape[0]}x{img_shape[1]})")
    print(f"Reprojection RMSE: {rms:.4f} px")
    print(f"fx = {K[0,0]:.2f}, fy = {K[1,1]:.2f}, cx = {K[0,2]:.2f}, cy = {K[1,2]:.2f}")
    print(f"k1 = {d[0]:.5f}, k2 = {d[1]:.5f}, p1 = {d[2]:.5f}, p2 = {d[3]:.5f}, k3 = {d[4]:.5f}")


if __name__ == "__main__":
    main()
