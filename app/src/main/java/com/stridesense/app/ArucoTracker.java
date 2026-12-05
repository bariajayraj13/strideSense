package com.stridesense.app;

import android.media.Image;
import com.google.ar.core.Pose;
import java.nio.ByteBuffer;
import java.util.ArrayList;
import java.util.List;
import org.opencv.calib3d.Calib3d;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.MatOfDouble;
import org.opencv.core.MatOfPoint2f;
import org.opencv.core.MatOfPoint3f;
import org.opencv.core.Point;
import org.opencv.core.Point3;
import org.opencv.objdetect.ArucoDetector;
import org.opencv.objdetect.DetectorParameters;
import org.opencv.objdetect.Dictionary;
import org.opencv.objdetect.Objdetect;

/**
 * OpenCV 4.12 ArUco fiducial marker detector and 6-DoF PnP pose estimator.
 *
 * Coordinate Frames:
 * - OpenCV Camera Frame (C_cv): +X right, +Y down, +Z forward (optical axis).
 * - ARCore Camera Frame (C_ar): +X right, +Y up,   -Z forward (OpenGL convention).
 * - Conversion R_{ar<-cv} = diag(1, -1, -1), so p_ar = (t_x, -t_y, -t_z).
 * - World Frame (W): ARCore gravity-aligned frame (+Y up, horizontal plane is X-Z).
 * - Marker world pose: W_T_Mi = W_T_Ck * Ck_T_Mi.
 */
final class ArucoTracker {
    static final class Detection {
        final int markerId;
        final String name;
        // Camera-relative marker translation in OpenCV camera frame (metres)
        final double camTx, camTy, camTz;
        // World-frame marker pose (ARCore world coordinates, metres & yaw rad)
        final double worldX, worldY, worldZ, worldYaw;
        // Reprojection error in pixels (quality metric for outlier rejection)
        final double reprojectionErrorPx;
        // Distance from camera to marker in metres
        final double distanceMeters;

        Detection(int markerId, double camTx, double camTy, double camTz,
                  double worldX, double worldY, double worldZ, double worldYaw,
                  double reprojectionErrorPx, double distanceMeters) {
            this.markerId = markerId;
            this.name = "AR-" + markerId;
            this.camTx = camTx;
            this.camTy = camTy;
            this.camTz = camTz;
            this.worldX = worldX;
            this.worldY = worldY;
            this.worldZ = worldZ;
            this.worldYaw = worldYaw;
            this.reprojectionErrorPx = reprojectionErrorPx;
            this.distanceMeters = distanceMeters;
        }
    }

    private static final double MAX_REPROJ_ERROR_PX = 4.5;
    private static final double MIN_MARKER_DIST_M = 0.15;
    private static final double MAX_MARKER_DIST_M = 6.0;

    private final ArucoDetector detector;
    private byte[] yRowBuffer;

    ArucoTracker() {
        Dictionary dict = Objdetect.getPredefinedDictionary(Objdetect.DICT_4X4_50);
        DetectorParameters params = new DetectorParameters();
        params.set_cornerRefinementMethod(Objdetect.CORNER_REFINE_SUBPIX);
        this.detector = new ArucoDetector(dict, params);
    }

    /**
     * Detects ArUco markers in an ARCore YUV_420_888 CPU camera image and estimates
     * both camera-relative pose Ck_T_Mi (via SOLVEPNP_IPPE_SQUARE) and world pose W_T_Mi.
     */
    List<Detection> detectAndEstimate(Image yuvImage, Pose cameraWorldPose, CameraCalibration calibration) {
        List<Detection> results = new ArrayList<>();
        if (yuvImage == null || cameraWorldPose == null || calibration == null) return results;

        int width = yuvImage.getWidth();
        int height = yuvImage.getHeight();
        Image.Plane yPlane = yuvImage.getPlanes()[0];
        ByteBuffer yBuf = yPlane.getBuffer();
        int rowStride = yPlane.getRowStride();

        Mat gray = new Mat(height, width, CvType.CV_8UC1);
        List<Mat> corners = new ArrayList<>();
        Mat ids = new Mat();
        Mat cameraMatrix = null;
        MatOfDouble distCoeffs = null;

        try {
            if (rowStride == width) {
                int needed = width * height;
                if (yRowBuffer == null || yRowBuffer.length < needed) yRowBuffer = new byte[needed];
                yBuf.rewind();
                yBuf.get(yRowBuffer, 0, needed);
                gray.put(0, 0, yRowBuffer);
            } else {
                if (yRowBuffer == null || yRowBuffer.length < width) yRowBuffer = new byte[width];
                for (int r = 0; r < height; r++) {
                    yBuf.position(r * rowStride);
                    yBuf.get(yRowBuffer, 0, width);
                    gray.put(r, 0, yRowBuffer);
                }
            }

            detector.detectMarkers(gray, corners, ids);
            if (ids.empty() || corners.isEmpty()) return results;

            cameraMatrix = calibration.buildCameraMatrix(width, height);
            distCoeffs = calibration.buildDistCoeffs();
            double half = calibration.markerSizeMeters * 0.5;

            // Standard ArUco corner order: top-left, top-right, bottom-right, bottom-left
            MatOfPoint3f objectPoints = new MatOfPoint3f(
                    new Point3(-half,  half, 0.0),
                    new Point3( half,  half, 0.0),
                    new Point3( half, -half, 0.0),
                    new Point3(-half, -half, 0.0)
            );

            try {
                int count = (int) ids.total();
                int[] idArr = new int[count];
                ids.get(0, 0, idArr);

                for (int i = 0; i < count && i < corners.size(); i++) {
                    int markerId = idArr[i];
                    if (markerId < 0 || markerId >= 50) continue;

                    Mat cornerMat = corners.get(i);
                    Point[] imgCornerPts = new Point[4];
                    for (int c = 0; c < 4; c++) {
                        double[] xy = cornerMat.get(0, c);
                        imgCornerPts[c] = new Point(xy[0], xy[1]);
                    }
                    MatOfPoint2f imagePoints = new MatOfPoint2f(imgCornerPts);
                    Mat rvec = new Mat();
                    Mat tvec = new Mat();
                    Mat rotMat = new Mat();
                    MatOfPoint2f projected = new MatOfPoint2f();

                    try {
                        boolean ok = Calib3d.solvePnP(
                                objectPoints, imagePoints, cameraMatrix, distCoeffs,
                                rvec, tvec, false, Calib3d.SOLVEPNP_IPPE_SQUARE
                        );
                        if (!ok) continue;

                        double tx = tvec.get(0, 0)[0];
                        double ty = tvec.get(1, 0)[0];
                        double tz = tvec.get(2, 0)[0];
                        double dist = Math.sqrt(tx * tx + ty * ty + tz * tz);
                        if (tz <= 0 || dist < MIN_MARKER_DIST_M || dist > MAX_MARKER_DIST_M) continue;

                        // Compute reprojection RMSE in pixels for outlier filtering
                        Calib3d.projectPoints(objectPoints, rvec, tvec, cameraMatrix, distCoeffs, projected);
                        Point[] projPts = projected.toArray();
                        double sqErr = 0.0;
                        for (int c = 0; c < 4; c++) {
                            double dx = projPts[c].x - imgCornerPts[c].x;
                            double dy = projPts[c].y - imgCornerPts[c].y;
                            sqErr += dx * dx + dy * dy;
                        }
                        double reprojRmse = Math.sqrt(sqErr / 4.0);
                        if (reprojRmse > MAX_REPROJ_ERROR_PX) continue;

                        // Convert marker position from OpenCV camera frame to ARCore camera frame:
                        // p_ar = (tx, -ty, -tz)
                        float[] markerInArCam = new float[]{(float) tx, (float) (-ty), (float) (-tz)};
                        float[] markerWorld = cameraWorldPose.transformPoint(markerInArCam);

                        // Compute marker normal (+Z in marker frame) in ARCore world frame for marker yaw
                        Calib3d.Rodrigues(rvec, rotMat);
                        double nzCvX = rotMat.get(0, 2)[0];
                        double nzCvY = rotMat.get(1, 2)[0];
                        double nzCvZ = rotMat.get(2, 2)[0];
                        // Point at +0.2m along marker normal in OpenCV camera frame
                        float[] normalTipArCam = new float[]{
                                (float) (tx + 0.2 * nzCvX),
                                (float) (-(ty + 0.2 * nzCvY)),
                                (float) (-(tz + 0.2 * nzCvZ))
                        };
                        float[] normalTipWorld = cameraWorldPose.transformPoint(normalTipArCam);
                        double worldYaw = Math.atan2(
                                normalTipWorld[0] - markerWorld[0],
                                -(normalTipWorld[2] - markerWorld[2])
                        );

                        results.add(new Detection(
                                markerId, tx, ty, tz,
                                markerWorld[0], markerWorld[1], markerWorld[2], worldYaw,
                                reprojRmse, dist
                        ));
                    } finally {
                        imagePoints.release();
                        rvec.release();
                        tvec.release();
                        rotMat.release();
                        projected.release();
                    }
                }
            } finally {
                objectPoints.release();
            }
        } finally {
            gray.release();
            ids.release();
            for (Mat c : corners) c.release();
            if (cameraMatrix != null) cameraMatrix.release();
            if (distCoeffs != null) distCoeffs.release();
        }
        return results;
    }
}
