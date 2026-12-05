package com.stridesense.app;

import android.content.Context;
import android.content.SharedPreferences;
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.MatOfDouble;

/**
 * Stores camera intrinsic matrix K = [fx 0 cx; 0 fy cy; 0 0 1], distortion coefficients
 * [k1, k2, p1, p2, k3], and physical ArUco marker side length in metres.
 * Supports either ARCore factory intrinsics or user-calibrated OpenCV chessboard parameters.
 */
final class CameraCalibration {
    private static final String PREFS = "ie415_camera_cal";

    boolean useCustomCalibration;
    double fx = 600.0;
    double fy = 600.0;
    double cx = 320.0;
    double cy = 240.0;
    int imageWidth = 640;
    int imageHeight = 480;
    double k1 = 0.0, k2 = 0.0, p1 = 0.0, p2 = 0.0, k3 = 0.0;
    double markerSizeMeters = 0.12; // 120 mm default (matches PRINT-ARUCO-10-MARKERS-A4.pdf)
    double reprojectionRmsePx = 0.0;
    String source = "ARCORE_INTRINSICS";

    static CameraCalibration load(Context context) {
        SharedPreferences prefs = context.getSharedPreferences(PREFS, Context.MODE_PRIVATE);
        CameraCalibration cal = new CameraCalibration();
        cal.useCustomCalibration = prefs.getBoolean("use_custom", false);
        cal.fx = Double.longBitsToDouble(prefs.getLong("fx", Double.doubleToLongBits(600.0)));
        cal.fy = Double.longBitsToDouble(prefs.getLong("fy", Double.doubleToLongBits(600.0)));
        cal.cx = Double.longBitsToDouble(prefs.getLong("cx", Double.doubleToLongBits(320.0)));
        cal.cy = Double.longBitsToDouble(prefs.getLong("cy", Double.doubleToLongBits(240.0)));
        cal.imageWidth = prefs.getInt("w", 640);
        cal.imageHeight = prefs.getInt("h", 480);
        cal.k1 = Double.longBitsToDouble(prefs.getLong("k1", Double.doubleToLongBits(0.0)));
        cal.k2 = Double.longBitsToDouble(prefs.getLong("k2", Double.doubleToLongBits(0.0)));
        cal.p1 = Double.longBitsToDouble(prefs.getLong("p1", Double.doubleToLongBits(0.0)));
        cal.p2 = Double.longBitsToDouble(prefs.getLong("p2", Double.doubleToLongBits(0.0)));
        cal.k3 = Double.longBitsToDouble(prefs.getLong("k3", Double.doubleToLongBits(0.0)));
        cal.markerSizeMeters = Double.longBitsToDouble(prefs.getLong("marker_size_m", Double.doubleToLongBits(0.12)));
        cal.reprojectionRmsePx = Double.longBitsToDouble(prefs.getLong("rmse_px", Double.doubleToLongBits(0.0)));
        cal.source = cal.useCustomCalibration ? "CUSTOM_CALIBRATED" : "ARCORE_INTRINSICS";
        return cal;
    }

    void save(Context context) {
        SharedPreferences.Editor ed = context.getSharedPreferences(PREFS, Context.MODE_PRIVATE).edit();
        ed.putBoolean("use_custom", useCustomCalibration);
        ed.putLong("fx", Double.doubleToLongBits(fx));
        ed.putLong("fy", Double.doubleToLongBits(fy));
        ed.putLong("cx", Double.doubleToLongBits(cx));
        ed.putLong("cy", Double.doubleToLongBits(cy));
        ed.putInt("w", imageWidth);
        ed.putInt("h", imageHeight);
        ed.putLong("k1", Double.doubleToLongBits(k1));
        ed.putLong("k2", Double.doubleToLongBits(k2));
        ed.putLong("p1", Double.doubleToLongBits(p1));
        ed.putLong("p2", Double.doubleToLongBits(p2));
        ed.putLong("k3", Double.doubleToLongBits(k3));
        ed.putLong("marker_size_m", Double.doubleToLongBits(markerSizeMeters));
        ed.putLong("rmse_px", Double.doubleToLongBits(reprojectionRmsePx));
        ed.apply();
        source = useCustomCalibration ? "CUSTOM_CALIBRATED" : "ARCORE_INTRINSICS";
    }

    /** Updates intrinsics from ARCore's live CameraIntrinsics when not using custom calibration. */
    void updateFromArCore(float[] focal, float[] principal, int[] dims) {
        if (useCustomCalibration) return;
        if (focal != null && focal.length >= 2) {
            fx = focal[0];
            fy = focal[1];
        }
        if (principal != null && principal.length >= 2) {
            cx = principal[0];
            cy = principal[1];
        }
        if (dims != null && dims.length >= 2) {
            imageWidth = dims[0];
            imageHeight = dims[1];
        }
        source = "ARCORE_INTRINSICS";
    }

    /** Builds a 3x3 CV_64F camera matrix scaled if the live image resolution differs from calibration resolution. */
    Mat buildCameraMatrix(int liveWidth, int liveHeight) {
        double sx = (imageWidth > 0 && liveWidth > 0) ? (double) liveWidth / imageWidth : 1.0;
        double sy = (imageHeight > 0 && liveHeight > 0) ? (double) liveHeight / imageHeight : 1.0;
        Mat k = Mat.zeros(3, 3, CvType.CV_64F);
        k.put(0, 0, fx * sx);
        k.put(1, 1, fy * sy);
        k.put(0, 2, cx * sx);
        k.put(1, 2, cy * sy);
        k.put(2, 2, 1.0);
        return k;
    }

    MatOfDouble buildDistCoeffs() {
        return new MatOfDouble(k1, k2, p1, p2, k3);
    }

    JSONObject toJson() throws JSONException {
        JSONObject obj = new JSONObject();
        obj.put("source", source);
        obj.put("useCustomCalibration", useCustomCalibration);
        obj.put("fx", fx);
        obj.put("fy", fy);
        obj.put("cx", cx);
        obj.put("cy", cy);
        obj.put("imageWidth", imageWidth);
        obj.put("imageHeight", imageHeight);
        JSONArray dist = new JSONArray();
        dist.put(k1).put(k2).put(p1).put(p2).put(k3);
        obj.put("distCoeffs", dist);
        obj.put("markerSizeMeters", markerSizeMeters);
        obj.put("reprojectionRmsePx", reprojectionRmsePx);
        return obj;
    }
}
