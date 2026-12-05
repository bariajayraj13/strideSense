package com.stridesense.app;

import android.content.Context;
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;
import java.io.File;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;
import java.util.UUID;

final class SessionData {
    private SessionData() { }

    static final class TrackPoint {
        long elapsedMs;
        long timestampNs;
        double xMeters;
        double yMeters;
        double zMeters;
        double yawRad;
        double rawXMeters;
        double rawYMeters;
        int steps;
        String source;

        TrackPoint(long elapsedMs, long timestampNs, double xMeters, double yMeters, double zMeters,
                   double yawRad, double rawXMeters, double rawYMeters, int steps, String source) {
            this.elapsedMs = elapsedMs;
            this.timestampNs = timestampNs;
            this.xMeters = xMeters;
            this.yMeters = yMeters;
            this.zMeters = zMeters;
            this.yawRad = yawRad;
            this.rawXMeters = rawXMeters;
            this.rawYMeters = rawYMeters;
            this.steps = steps;
            this.source = source;
        }
    }

    static final class MarkerPoint {
        int markerId;
        String name;
        double xMeters;
        double yMeters;
        double zMeters;
        double yawRad;
        boolean fixedAnchor;
        long firstSeenMs;
        int sightings;
        double lastReprojErrorPx;

        MarkerPoint(int markerId, String name, double xMeters, double yMeters, double zMeters,
                    double yawRad, boolean fixedAnchor, long firstSeenMs) {
            this.markerId = markerId;
            this.name = name;
            this.xMeters = xMeters;
            this.yMeters = yMeters;
            this.zMeters = zMeters;
            this.yawRad = yawRad;
            this.fixedAnchor = fixedAnchor;
            this.firstSeenMs = firstSeenMs;
            this.sightings = fixedAnchor ? 0 : 1;
        }
    }

    static final class MarkerObservationLog {
        long elapsedMs;
        long timestampNs;
        int markerId;
        double camTx, camTy, camTz;
        double distanceMeters;
        double reprojErrorPx;

        MarkerObservationLog(long elapsedMs, long timestampNs, int markerId,
                             double camTx, double camTy, double camTz,
                             double distanceMeters, double reprojErrorPx) {
            this.elapsedMs = elapsedMs;
            this.timestampNs = timestampNs;
            this.markerId = markerId;
            this.camTx = camTx;
            this.camTy = camTy;
            this.camTz = camTz;
            this.distanceMeters = distanceMeters;
            this.reprojErrorPx = reprojErrorPx;
        }
    }

    static final class MotionSession {
        String id = UUID.randomUUID().toString();
        long startedAtMs = System.currentTimeMillis();
        long endedAtMs;
        String mode; // ARCORE_VIO_ARUCO, ARCORE_VIO_BASELINE, SENSOR_PDR
        boolean arucoCorrectionEnabled = true;
        boolean relocalizationMode = false;
        boolean relocalized = false;
        long relocalizationTimeMs = -1L;
        double relocalizationErrorM = 0.0;
        int loopClosureCount = 0;
        double lastResidualBeforeM = 0.0;
        double lastResidualAfterM = 0.0;
        int framesProcessed = 0;
        int framesWithMarkers = 0;
        double avgFps = 0.0;
        int stepCount;
        CameraCalibration calibrationSnapshot;
        final List<TrackPoint> points = new ArrayList<>();
        final List<MarkerPoint> markers = new ArrayList<>();
        final List<MarkerObservationLog> observations = new ArrayList<>();
        final List<ImuLogger.Sample> imuSamples = new ArrayList<>();

        MotionSession(String mode) { this.mode = mode; }

        double distanceMeters() {
            double total = 0;
            for (int i = 1; i < points.size(); i++) {
                TrackPoint a = points.get(i - 1), b = points.get(i);
                total += Math.hypot(b.xMeters - a.xMeters, b.yMeters - a.yMeters);
            }
            return total;
        }

        double rawDistanceMeters() {
            double total = 0;
            for (int i = 1; i < points.size(); i++) {
                TrackPoint a = points.get(i - 1), b = points.get(i);
                total += Math.hypot(b.rawXMeters - a.rawXMeters, b.rawYMeters - a.rawYMeters);
            }
            return total;
        }

        double endpointDistanceFromStart() {
            if (points.size() < 2) return 0.0;
            TrackPoint first = points.get(0);
            TrackPoint last = points.get(points.size() - 1);
            return Math.hypot(last.xMeters - first.xMeters, last.yMeters - first.yMeters);
        }

        double markerDetectionRatePct() {
            return framesProcessed > 0 ? (100.0 * framesWithMarkers / framesProcessed) : 0.0;
        }

        long durationMs() {
            long end = endedAtMs > 0 ? endedAtMs : System.currentTimeMillis();
            return Math.max(0, end - startedAtMs);
        }
    }

    static final class Store {
        private static final String FOLDER = "sessions";

        private static File directory(Context context) {
            File dir = new File(context.getFilesDir(), FOLDER);
            if (!dir.exists() && !dir.mkdirs()) throw new IllegalStateException("Could not create session folder");
            return dir;
        }

        static File save(Context context, MotionSession session) throws IOException {
            if (session.endedAtMs == 0) session.endedAtMs = System.currentTimeMillis();
            String safeId = session.id.replaceAll("[^A-Za-z0-9_-]", "");
            File file = new File(directory(context), "session_" + session.startedAtMs + "_" + safeId + ".json");
            try (java.io.FileOutputStream stream = new java.io.FileOutputStream(file)) {
                stream.write(toJson(session).getBytes(java.nio.charset.StandardCharsets.UTF_8));
            }
            return file;
        }

        static List<File> list(Context context) {
            File[] files = directory(context).listFiles((dir, name) -> name.toLowerCase(Locale.US).endsWith(".json"));
            List<File> result = new ArrayList<>();
            if (files != null) {
                java.util.Collections.addAll(result, files);
                result.sort((a, b) -> Long.compare(b.lastModified(), a.lastModified()));
            }
            return result;
        }

        static MotionSession load(File file) throws IOException, JSONException {
            java.io.ByteArrayOutputStream bytes = new java.io.ByteArrayOutputStream();
            try (java.io.InputStream input = new java.io.FileInputStream(file)) {
                byte[] buffer = new byte[4096];
                int count;
                while ((count = input.read(buffer)) != -1) bytes.write(buffer, 0, count);
            }
            JSONObject root = new JSONObject(new String(bytes.toByteArray(), java.nio.charset.StandardCharsets.UTF_8));
            String mode = root.optString("trackingMode", root.optString("mode", "ARCORE_VIO_ARUCO"));
            MotionSession session = new MotionSession(mode);
            session.id = root.optString("id", UUID.randomUUID().toString());
            session.startedAtMs = root.optLong("startedAtMs", file.lastModified());
            session.endedAtMs = root.optLong("endedAtMs", 0);
            session.stepCount = root.optInt("stepCount", 0);
            session.arucoCorrectionEnabled = root.optBoolean("arucoCorrectionEnabled", true);
            session.relocalizationMode = root.optBoolean("relocalizationMode", false);
            session.relocalized = root.optBoolean("relocalized", false);
            session.relocalizationTimeMs = root.optLong("relocalizationTimeMs", -1L);
            session.relocalizationErrorM = root.optDouble("relocalizationErrorM", 0.0);
            session.loopClosureCount = root.optInt("loopClosureCount", 0);
            session.lastResidualBeforeM = root.optDouble("lastResidualBeforeM", 0.0);
            session.lastResidualAfterM = root.optDouble("lastResidualAfterM", 0.0);
            session.framesProcessed = root.optInt("framesProcessed", 0);
            session.framesWithMarkers = root.optInt("framesWithMarkers", 0);
            session.avgFps = root.optDouble("avgFps", 0.0);

            JSONArray points = root.optJSONArray("points");
            if (points != null) for (int i = 0; i < points.length(); i++) {
                JSONObject p = points.optJSONObject(i);
                if (p == null) continue;
                double xm = p.optDouble("xMeters", 0.0);
                double ym = p.optDouble("yMeters", 0.0);
                session.points.add(new TrackPoint(
                        p.optLong("elapsedMs", 0L),
                        p.optLong("timestampNs", 0L),
                        xm, ym,
                        p.optDouble("zMeters", 0.0),
                        p.optDouble("yawRad", 0.0),
                        p.optDouble("rawXMeters", xm),
                        p.optDouble("rawYMeters", ym),
                        p.optInt("steps", 0),
                        p.optString("source", "unknown")
                ));
            }
            JSONArray markers = root.optJSONArray("markers");
            if (markers != null) for (int i = 0; i < markers.length(); i++) {
                JSONObject m = markers.optJSONObject(i);
                if (m == null) continue;
                MarkerPoint point = new MarkerPoint(
                        m.optInt("markerId", -1),
                        m.optString("name", "AR-?"),
                        m.optDouble("xMeters", 0.0),
                        m.optDouble("yMeters", 0.0),
                        m.optDouble("zMeters", 0.0),
                        m.optDouble("yawRad", 0.0),
                        m.optBoolean("fixedAnchor", false),
                        m.optLong("firstSeenMs", 0L)
                );
                point.sightings = m.optInt("sightings", 1);
                point.lastReprojErrorPx = m.optDouble("lastReprojErrorPx", 0.0);
                session.markers.add(point);
            }
            return session;
        }

        static String displayName(File file) {
            try {
                MotionSession session = load(file);
                String date = new SimpleDateFormat("MMM d, HH:mm", Locale.getDefault())
                        .format(new Date(session.startedAtMs));
                String tag = session.arucoCorrectionEnabled ? "SLAM" : "BASE";
                return date + " · " + tag + " · " + session.points.size() + " pts · " + session.markers.size() + " ArUco";
            } catch (Exception ignored) { return file.getName(); }
        }

        static String toJson(MotionSession session) {
            JSONObject root = new JSONObject();
            JSONArray points = new JSONArray();
            JSONArray markers = new JSONArray();
            JSONArray observations = new JSONArray();
            JSONArray imu = new JSONArray();
            try {
                root.put("format", "StrideSense IE415 Visual-Inertial ArUco SLAM");
                root.put("formatVersion", 3);
                root.put("id", session.id);
                root.put("startedAtMs", session.startedAtMs);
                root.put("endedAtMs", session.endedAtMs);
                root.put("durationMs", session.durationMs());
                root.put("trackingMode", session.mode);
                root.put("arucoCorrectionEnabled", session.arucoCorrectionEnabled);
                root.put("relocalizationMode", session.relocalizationMode);
                root.put("relocalized", session.relocalized);
                root.put("relocalizationTimeMs", session.relocalizationTimeMs);
                root.put("relocalizationErrorM", session.relocalizationErrorM);
                root.put("loopClosureCount", session.loopClosureCount);
                root.put("lastResidualBeforeM", session.lastResidualBeforeM);
                root.put("lastResidualAfterM", session.lastResidualAfterM);
                root.put("framesProcessed", session.framesProcessed);
                root.put("framesWithMarkers", session.framesWithMarkers);
                root.put("markerDetectionRatePct", session.markerDetectionRatePct());
                root.put("avgFps", session.avgFps);
                root.put("stepCount", session.stepCount);
                root.put("estimatedDistanceMeters", session.distanceMeters());
                root.put("rawVioDistanceMeters", session.rawDistanceMeters());
                root.put("endpointDistanceFromStartMeters", session.endpointDistanceFromStart());
                if (session.calibrationSnapshot != null) {
                    root.put("cameraCalibration", session.calibrationSnapshot.toJson());
                }

                for (TrackPoint p : session.points) {
                    points.put(new JSONObject()
                            .put("elapsedMs", p.elapsedMs)
                            .put("timestampNs", p.timestampNs)
                            .put("xMeters", p.xMeters)
                            .put("yMeters", p.yMeters)
                            .put("zMeters", p.zMeters)
                            .put("yawRad", p.yawRad)
                            .put("rawXMeters", p.rawXMeters)
                            .put("rawYMeters", p.rawYMeters)
                            .put("steps", p.steps)
                            .put("source", p.source));
                }
                for (MarkerPoint m : session.markers) {
                    markers.put(new JSONObject()
                            .put("markerId", m.markerId)
                            .put("name", m.name)
                            .put("xMeters", m.xMeters)
                            .put("yMeters", m.yMeters)
                            .put("zMeters", m.zMeters)
                            .put("yawRad", m.yawRad)
                            .put("fixedAnchor", m.fixedAnchor)
                            .put("firstSeenMs", m.firstSeenMs)
                            .put("sightings", m.sightings)
                            .put("lastReprojErrorPx", m.lastReprojErrorPx));
                }
                for (MarkerObservationLog o : session.observations) {
                    observations.put(new JSONObject()
                            .put("elapsedMs", o.elapsedMs)
                            .put("timestampNs", o.timestampNs)
                            .put("markerId", o.markerId)
                            .put("camTx", o.camTx)
                            .put("camTy", o.camTy)
                            .put("camTz", o.camTz)
                            .put("distanceMeters", o.distanceMeters)
                            .put("reprojErrorPx", o.reprojErrorPx));
                }
                for (ImuLogger.Sample s : session.imuSamples) {
                    imu.put(new JSONObject()
                            .put("timestampNs", s.timestampNs)
                            .put("elapsedMs", s.elapsedMs)
                            .put("type", s.type)
                            .put("x", s.x)
                            .put("y", s.y)
                            .put("z", s.z));
                }
                root.put("points", points);
                root.put("markers", markers);
                root.put("markerObservations", observations);
                root.put("imuSampleCount", session.imuSamples.size());
                root.put("imuSamples", imu);
            } catch (JSONException e) { throw new IllegalStateException("Could not serialize session", e); }
            return root.toString();
        }

        static String toCsv(MotionSession session) {
            StringBuilder csv = new StringBuilder();
            csv.append("format,StrideSense IE415 Visual-Inertial ArUco SLAM\n");
            csv.append("tracking_mode,").append(session.mode).append('\n');
            csv.append("aruco_correction_enabled,").append(session.arucoCorrectionEnabled).append('\n');
            csv.append("relocalization_mode,").append(session.relocalizationMode).append('\n');
            csv.append("relocalized,").append(session.relocalized).append('\n');
            csv.append("relocalization_time_ms,").append(session.relocalizationTimeMs).append('\n');
            csv.append(String.format(Locale.US, "relocalization_error_m,%.4f%n", session.relocalizationErrorM));
            csv.append("loop_closures,").append(session.loopClosureCount).append('\n');
            csv.append(String.format(Locale.US, "last_lc_residual_before_m,%.4f%n", session.lastResidualBeforeM));
            csv.append(String.format(Locale.US, "last_lc_residual_after_m,%.4f%n", session.lastResidualAfterM));
            csv.append(String.format(Locale.US, "marker_detection_rate_pct,%.2f%n", session.markerDetectionRatePct()));
            csv.append(String.format(Locale.US, "avg_fps,%.1f%n", session.avgFps));
            csv.append("imu_samples_logged,").append(session.imuSamples.size()).append('\n');
            csv.append("started_at,").append(new SimpleDateFormat("yyyy-MM-dd'T'HH:mm:ssXXX", Locale.US)
                    .format(new Date(session.startedAtMs))).append('\n');
            csv.append("steps,").append(session.stepCount).append('\n');
            csv.append(String.format(Locale.US, "slam_distance_m,%.3f%n", session.distanceMeters()));
            csv.append(String.format(Locale.US, "raw_vio_distance_m,%.3f%n", session.rawDistanceMeters()));
            csv.append("elapsed_ms,timestamp_ns,slam_x_m,slam_y_m,alt_z_m,yaw_rad,raw_vio_x_m,raw_vio_y_m,steps,source\n");
            for (TrackPoint p : session.points) {
                csv.append(String.format(Locale.US, "%d,%d,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%d,%s%n",
                        p.elapsedMs, p.timestampNs, p.xMeters, p.yMeters, p.zMeters, p.yawRad,
                        p.rawXMeters, p.rawYMeters, p.steps, p.source));
            }
            csv.append("\nmarker_id,marker,x_m,y_m,z_m,yaw_rad,fixed_anchor,first_seen_ms,sightings,last_reproj_px\n");
            for (MarkerPoint m : session.markers) {
                csv.append(String.format(Locale.US, "%d,%s,%.5f,%.5f,%.5f,%.5f,%b,%d,%d,%.3f%n",
                        m.markerId, m.name, m.xMeters, m.yMeters, m.zMeters, m.yawRad,
                        m.fixedAnchor, m.firstSeenMs, m.sightings, m.lastReprojErrorPx));
            }
            return csv.toString();
        }
    }
}
