package com.stridesense.app;

import android.Manifest;
import android.app.Activity;
import android.app.AlertDialog;
import android.content.Intent;
import android.content.pm.PackageManager;
import android.graphics.Color;
import android.graphics.Typeface;
import android.graphics.drawable.GradientDrawable;
import android.net.Uri;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.os.SystemClock;
import android.view.Gravity;
import android.view.View;
import android.view.WindowManager;
import android.widget.CheckBox;
import android.widget.EditText;
import android.widget.FrameLayout;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;
import android.widget.Toast;
import com.google.ar.core.ArCoreApk;
import com.google.ar.core.Config;
import com.google.ar.core.Session;
import java.io.File;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import org.opencv.android.OpenCVLoader;
import static com.stridesense.app.SessionData.MarkerObservationLog;
import static com.stridesense.app.SessionData.MarkerPoint;
import static com.stridesense.app.SessionData.MotionSession;
import static com.stridesense.app.SessionData.TrackPoint;

/**
 * StrideSense IE415 — Visual-Inertial SLAM with OpenCV ArUco Fiducial Anchors.
 *
 * Key upgrades for IE415:
 * 1. Real OpenCV 4.12 ArUco detection (DICT_4X4_50, IDs 0..9) + SOLVEPNP_IPPE_SQUARE pose estimation.
 * 2. Camera calibration manager (ARCore factory intrinsics or custom OpenCV chessboard parameters).
 * 3. Synchronized raw IMU (Accelerometer + Gyroscope) logging on monotonic hardware timestamps.
 * 4. 2D SE(2) Pose-Graph optimizer for loop closure + saved marker-map relocalization (Repeat Run).
 * 5. Baseline toggle (VIO-Only vs VIO+ArUco SLAM) with parallel baseline/SLAM trajectory export.
 * 6. Outlier velocity-spike rejection fix and pitch warning for floor-pointing drift.
 */
public final class MainActivity extends Activity {
    private static final int CAMERA_REQUEST = 40;
    private static final int EXPORT_REQUEST = 41;
    private static final String MODE_SLAM = "ARCORE_VIO_ARUCO";
    private static final String MODE_BASELINE = "ARCORE_VIO_BASELINE";
    private static final String MODE_PDR = "SENSOR_PDR";

    private final int ink = 0xff0a1016, surface = 0xff121b24, raised = 0xff192632;
    private final int mint = 0xff54e2bd, blue = 0xff83a9ff, amber = 0xffffc15a, cyan = 0xff38bdf8;
    private final int white = 0xfff0f5f8, muted = 0xff98a8b5;
    private final Handler handler = new Handler(Looper.getMainLooper());

    private FrameLayout previewBox;
    private ArCameraPreview arPreview;
    private FallbackCameraPreview fallbackPreview;
    private TrajectoryView mapView;
    private TextView cameraStatus, markerBadge, statusLine, modeValue, diagLine;
    private TextView timeValue, stepsValue, distanceValue, markersValue;
    private TextView startButton, stopButton, saveButton, loadButton, modeToggleButton, relocMapButton;

    private Session arSession;
    private PdrTracker pdr;
    private ImuLogger imuLogger;
    private CameraCalibration calibration;
    private ArucoTracker arucoTracker;
    private final SlamGraphOptimizer slam = new SlamGraphOptimizer();
    private MotionSession currentSession;
    private List<MarkerPoint> loadedPriorMarkers = new ArrayList<>();
    private final Map<Integer, Double> lastMarkerReproj = new HashMap<>();

    private boolean openCvReady;
    private boolean arucoCorrectionEnabled = true;
    private boolean recording, resumed, arTracking, arAvailabilityChecking, installRequested = true, cameraReady;
    private boolean fallbackActive;

    private double originX, originY, originZ, originYaw;
    private boolean hasOrigin, hasValidPose;
    private double smoothX, smoothY, lastValidX, lastValidY, lastAltZ;
    private int consecutiveSpikeRejects;
    private long lastPoseTime, lastPointTime, recordingStartElapsed;
    private float latestFps;
    private double fpsSum;
    private int fpsSamples;
    private String exportText = "", exportMime = "application/json", exportExtension = "json";

    private final Runnable ticker = new Runnable() {
        @Override public void run() { refreshStats(); handler.postDelayed(this, 500); }
    };

    @Override protected void onCreate(Bundle state) {
        super.onCreate(state);
        getWindow().setStatusBarColor(ink);
        getWindow().setNavigationBarColor(ink);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);

        openCvReady = OpenCVLoader.initLocal();
        calibration = CameraCalibration.load(this);
        if (openCvReady) {
            arucoTracker = new ArucoTracker();
        }
        pdr = new PdrTracker(this, this::onPdrStep);
        imuLogger = new ImuLogger(this);

        buildUi();
        if (arPreview != null) arPreview.setArucoPipeline(arucoTracker, calibration);
        handler.post(ticker);

        if (checkSelfPermission(Manifest.permission.CAMERA) == PackageManager.PERMISSION_GRANTED) prepareArCore();
        else requestPermissions(new String[]{Manifest.permission.CAMERA}, CAMERA_REQUEST);
    }

    private void buildUi() {
        ScrollView scroll = new ScrollView(this);
        scroll.setFillViewport(true);
        scroll.setClipToPadding(false);
        scroll.setBackgroundColor(ink);
        scroll.setPadding(dp(16), dp(12), dp(16), dp(28));
        LinearLayout content = new LinearLayout(this);
        content.setOrientation(LinearLayout.VERTICAL);
        scroll.addView(content);

        content.addView(text("I E 4 1 5   /   V I S U A L - I N E R T I A L   A R U C O   S L A M", 9, mint, true), margin(0, 0, 0, 6));
        content.addView(text("StrideSense SLAM", 25, white, true), margin(0, 0, 0, 4));
        content.addView(text("OpenCV ArUco PnP, SE(2) pose-graph loop closure & map relocalization.", 12, muted, false), margin(0, 0, 0, 12));

        LinearLayout topPills = row();
        topPills.addView(pill(openCvReady ? "OPENCV 4.12 ARUCO" : "OPENCV ERROR", openCvReady ? mint : amber));
        topPills.addView(space(6));
        topPills.addView(pill("DICT_4X4_50 (0-9)", amber));
        topPills.addView(space(6));
        topPills.addView(pill("POSE GRAPH", cyan));
        content.addView(topPills, margin(0, 0, 0, 12));

        // Camera Preview Card
        LinearLayout cameraCard = card();
        LinearLayout cameraHeader = row();
        cameraHeader.setPadding(dp(13), dp(10), dp(13), dp(9));
        cameraHeader.addView(text("LIVE CAMERA + ARUCO PnP", 10, white, true), new LinearLayout.LayoutParams(0, dp(16), 1));
        cameraHeader.addView(text("HOLD UPRIGHT", 9, mint, true));
        cameraCard.addView(cameraHeader);

        previewBox = new FrameLayout(this);
        previewBox.setBackground(rounded(0xff05090c, 15));
        previewBox.setClipToOutline(true);
        arPreview = new ArCameraPreview(this, update -> runOnUiThread(() -> handleArFrame(update)));
        fallbackPreview = new FallbackCameraPreview(this);
        fallbackPreview.setVisibility(View.GONE);
        previewBox.addView(arPreview, new FrameLayout.LayoutParams(-1, dp(210)));
        previewBox.addView(fallbackPreview, new FrameLayout.LayoutParams(-1, dp(210)));

        TextView reticle = text("+", 26, 0xccffffff, false);
        reticle.setGravity(Gravity.CENTER);
        previewBox.addView(reticle, new FrameLayout.LayoutParams(dp(36), dp(36), Gravity.CENTER));

        markerBadge = text("0 ARUCO", 9, amber, true);
        markerBadge.setBackground(rounded(0xdd101820, 9));
        markerBadge.setPadding(dp(9), dp(6), dp(9), dp(6));
        FrameLayout.LayoutParams markerParams = new FrameLayout.LayoutParams(-2, -2, Gravity.TOP | Gravity.END);
        markerParams.setMargins(0, dp(10), dp(10), 0);
        previewBox.addView(markerBadge, markerParams);

        cameraStatus = text("Checking ARCore and OpenCV…", 10, white, true);
        cameraStatus.setBackground(rounded(0xdd0a1016, 9));
        cameraStatus.setPadding(dp(9), dp(7), dp(9), dp(7));
        cameraStatus.setMaxLines(2);
        FrameLayout.LayoutParams statusParams = new FrameLayout.LayoutParams(-2, -2, Gravity.BOTTOM | Gravity.START);
        statusParams.setMargins(dp(10), 0, dp(10), dp(10));
        previewBox.addView(cameraStatus, statusParams);

        LinearLayout.LayoutParams previewParams = new LinearLayout.LayoutParams(-1, dp(210));
        previewParams.setMargins(dp(9), 0, dp(9), dp(9));
        cameraCard.addView(previewBox, previewParams);
        content.addView(cameraCard, margin(0, 0, 0, 10));

        // Status & Diagnostics Card
        LinearLayout statusCard = card();
        statusCard.setPadding(dp(13), dp(10), dp(13), dp(10));
        LinearLayout statusRow = row();
        View dot = new View(this); dot.setBackground(rounded(mint, 20));
        statusRow.addView(dot, new LinearLayout.LayoutParams(dp(8), dp(8)));
        statusLine = text("Waiting for camera permission", 12, white, true);
        statusRow.addView(statusLine, new LinearLayout.LayoutParams(0, -2, 1) {{ leftMargin = dp(8); }});
        statusCard.addView(statusRow);
        modeValue = text("Mode: VIO + ArUco Pose-Graph SLAM", 10, muted, false);
        statusCard.addView(modeValue, margin(dp(16), 4, 0, 0));
        diagLine = text("FPS: 0 · IMU: 0 Hz · Loop Closures: 0 · LC Residual: 0.00 m · Alt Z: 0.00 m", 9.5f, cyan, false);
        statusCard.addView(diagLine, margin(dp(16), 5, 0, 0));
        content.addView(statusCard, margin(0, 0, 0, 10));

        // Primary Metrics Strip
        LinearLayout stats = new LinearLayout(this);
        stats.setOrientation(LinearLayout.HORIZONTAL);
        stats.setGravity(Gravity.CENTER_VERTICAL);
        stats.setBackground(rounded(surface, 16));
        stats.setPadding(dp(3), dp(9), dp(3), dp(9));
        Stat timer = stat("TIME", "00:00");
        Stat steps = stat("STEPS", "0");
        Stat distance = stat("SLAM DIST", "0.00 m");
        Stat markerCount = stat("ARUCO MAP", "0");
        timeValue = timer.value; stepsValue = steps.value; distanceValue = distance.value; markersValue = markerCount.value;
        stats.addView(timer.view, new LinearLayout.LayoutParams(0, -2, 1)); stats.addView(separator());
        stats.addView(steps.view, new LinearLayout.LayoutParams(0, -2, 0.9f)); stats.addView(separator());
        stats.addView(distance.view, new LinearLayout.LayoutParams(0, -2, 1.25f)); stats.addView(separator());
        stats.addView(markerCount.view, new LinearLayout.LayoutParams(0, -2, 1));
        content.addView(stats, margin(0, 0, 0, 14));

        // Floor Map Card
        LinearLayout mapHeading = row();
        mapHeading.addView(text("Live room map", 17, white, true), new LinearLayout.LayoutParams(0, -2, 1));
        mapHeading.addView(pill("2D TOP VIEW · M", blue));
        content.addView(mapHeading, margin(0, 0, 0, 8));
        LinearLayout mapCard = card();
        mapCard.setPadding(dp(7), dp(7), dp(7), dp(7));
        mapView = new TrajectoryView(this);
        mapCard.addView(mapView, new LinearLayout.LayoutParams(-1, dp(255)));
        content.addView(mapCard, margin(0, 0, 0, 6));
        content.addView(text("Mint: ArUco SLAM   •   Dashed: Raw VIO Baseline   •   Gold: ArUco   •   Cyan [A]: Anchor", 9.5f, muted, false), margin(dp(3), 0, 0, 13));

        // Session Controls
        content.addView(text("SESSION & EXPERIMENT CONTROLS", 10, muted, true), margin(0, 0, 0, 8));
        LinearLayout controls = card();
        controls.setPadding(dp(8), dp(8), dp(8), dp(8));

        LinearLayout rowOne = row();
        startButton = action("▶ START", true, this::startRecording);
        stopButton = action("■ STOP", false, this::stopRecording);
        TextView reset = action("↺ RESET", false, this::resetSession);
        rowOne.addView(startButton, weightedButton()); rowOne.addView(stopButton, weightedButton()); rowOne.addView(reset, weightedButton());
        controls.addView(rowOne);

        LinearLayout rowTwo = row(); rowTwo.setPadding(0, dp(7), 0, 0);
        modeToggleButton = action("SLAM: VIO+ArUco", false, this::toggleBaselineMode);
        relocMapButton = action("LOAD MAP (RELOC)", false, this::showLoadMapForRelocalization);
        TextView camCal = action("CAMERA CAL", false, this::showCameraCalibrationDialog);
        rowTwo.addView(modeToggleButton, weightedButton()); rowTwo.addView(relocMapButton, weightedButton()); rowTwo.addView(camCal, weightedButton());
        controls.addView(rowTwo);

        LinearLayout rowThree = row(); rowThree.setPadding(0, dp(7), 0, 0);
        saveButton = action("SAVE", false, this::saveCurrentSession);
        loadButton = action("LOAD RUN", false, this::showSavedSessions);
        TextView csv = action("CSV", false, () -> exportSession("csv"));
        TextView json = action("JSON", false, () -> exportSession("json"));
        rowThree.addView(saveButton, weightedButton()); rowThree.addView(loadButton, weightedButton());
        rowThree.addView(csv, weightedButton()); rowThree.addView(json, weightedButton());
        controls.addView(rowThree);

        LinearLayout rowFour = row(); rowFour.setPadding(0, dp(7), 0, 0);
        rowFour.addView(action("CALIBRATE PDR", false, this::showCalibration), weightedButton());
        rowFour.addView(action("EXPERIMENT GUIDE", false, this::showMarkerGuide), weightedButton());
        controls.addView(rowFour);
        content.addView(controls, margin(0, 0, 0, 12));

        LinearLayout note = card(); note.setPadding(dp(12), dp(11), dp(12), dp(11));
        note.addView(text("IE415 ARCHITECTURE A PIPELINE", 10, mint, true), margin(0, 0, 0, 5));
        note.addView(text("Hold the phone upright facing walls and printed ArUco markers (IDs 0–9, 120 mm). Vertical hand motion is tracked on Alt Z without corrupting the 2D floor map. Export JSON and run tools/evaluate_slam.py for all Section 9 quantitative metrics.", 10.5f, muted, false));
        content.addView(note, margin(0, 0, 0, 10));

        setContentView(scroll);
        refreshStats();
    }

    private void toggleBaselineMode() {
        if (recording) {
            toast("Stop recording before switching SLAM / Baseline mode");
            return;
        }
        arucoCorrectionEnabled = !arucoCorrectionEnabled;
        modeToggleButton.setText(arucoCorrectionEnabled ? "SLAM: VIO+ArUco" : "BASE: VIO ONLY");
        modeValue.setText(arucoCorrectionEnabled
                ? "Mode: VIO + ArUco Pose-Graph SLAM (loop closure & anchoring ON)"
                : "Mode: VIO-Only Baseline (ArUco corrections OFF for baseline comparison)");
        refreshStats();
    }

    private void prepareArCore() {
        if (checkSelfPermission(Manifest.permission.CAMERA) != PackageManager.PERMISSION_GRANTED || isFinishing()) return;
        if (arSession != null) {
            try { arSession.resume(); useArCamera(); }
            catch (Exception e) {
                try { arSession.close(); } catch (Exception ignored) { }
                arSession = null;
                showFallback("ARCore could not resume. Sensor-only mode is available.");
            }
            return;
        }
        if (arAvailabilityChecking) return;
        arAvailabilityChecking = true;
        cameraStatus.setText("Checking ARCore support…");
        ArCoreApk.getInstance().checkAvailabilityAsync(this, availability -> {
            arAvailabilityChecking = false;
            if (isFinishing() || isDestroyed()) return;
            if (!availability.isSupported()) { showFallback("ARCore is not supported on this phone."); return; }
            try {
                ArCoreApk.InstallStatus result = ArCoreApk.getInstance().requestInstall(this, installRequested);
                if (result == ArCoreApk.InstallStatus.INSTALL_REQUESTED) {
                    installRequested = false;
                    showFallback("Install Google Play Services for AR to enable VIO tracking.");
                } else createArSession();
            } catch (Exception e) { showFallback("ARCore setup failed. Sensor-only mode is available."); }
        });
    }

    private void createArSession() {
        Session created = null;
        try {
            created = new Session(this);
            Config config = new Config(created);
            config.setUpdateMode(Config.UpdateMode.LATEST_CAMERA_IMAGE);
            config.setFocusMode(Config.FocusMode.AUTO);
            created.configure(config);
            arSession = created;
            cameraReady = true;
            arPreview.setArucoPipeline(arucoTracker, calibration);
            arPreview.setTrackingSession(created);
            useArCamera();
            cameraStatus.setText("ARCore VIO + OpenCV ArUco ready · hold phone upright");
            modeValue.setText(arucoCorrectionEnabled
                    ? "Mode: VIO + ArUco Pose-Graph SLAM · 10 markers (IDs 0–9)"
                    : "Mode: VIO-Only Baseline · ArUco corrections OFF");
            if (resumed) created.resume();
        } catch (Exception e) {
            if (created != null) try { created.close(); } catch (Exception ignored) { }
            arSession = null;
            showFallback("ARCore setup failed. Sensor-only mode is available.");
        }
    }

    private void useArCamera() {
        fallbackActive = false;
        fallbackPreview.stopPreview();
        fallbackPreview.setVisibility(View.GONE);
        arPreview.setVisibility(View.VISIBLE);
    }

    private void showFallback(String message) {
        fallbackActive = true;
        cameraReady = true;
        if (arSession != null) { try { arSession.pause(); } catch (Exception ignored) { } }
        arPreview.setVisibility(View.GONE);
        fallbackPreview.setVisibility(View.VISIBLE);
        if (resumed) fallbackPreview.startPreview();
        cameraStatus.setText("Camera preview · sensor fallback");
        statusLine.setText("Sensor dead-reckoning available");
        modeValue.setText(message + " Calibrate stride length for PDR fallback.");
        refreshStats();
    }

    private void handleArFrame(ArCameraPreview.PoseUpdate update) {
        if (isFinishing() || isDestroyed()) return;
        arTracking = update.tracking;
        latestFps = update.fps;

        if (!update.tracking) {
            if (arSession != null) cameraStatus.setText("ARCore searching · point upright at textured walls");
            if (recording && currentSession != null && !MODE_PDR.equals(currentSession.mode)) {
                statusLine.setText("Recording · waiting for VIO lock");
            }
            return;
        }

        // Warn user if pointing straight down at the floor (the #1 cause of VIO drift)
        if (update.pitchDeg < -55.0) {
            cameraStatus.setText("⚠ Tilt phone UP toward walls/markers (not down at floor)");
        } else if (update.markers.isEmpty()) {
            cameraStatus.setText(String.format(Locale.US, "VIO tracking · OpenCV ArUco active (%.0f FPS)", update.fps));
        } else {
            StringBuilder seen = new StringBuilder("ARUCO DETECTED · ");
            for (int i = 0; i < update.markers.size(); i++) {
                ArucoTracker.Detection d = update.markers.get(i);
                if (i > 0) seen.append(", ");
                seen.append(String.format(Locale.US, "%s (%.2fm, %.1fpx)", d.name, d.distanceMeters, d.reprojectionErrorPx));
            }
            cameraStatus.setText(seen.toString());
        }

        if (!hasOrigin) {
            originX = update.x;
            originY = update.y;
            originZ = update.z;
            originYaw = update.yaw;
            hasOrigin = true;
        }

        double[] mapXY = toMap(update.x, update.z);
        double mapYaw = SlamGraphOptimizer.normalizeAngle(update.yaw - originYaw);
        double altZ = update.y - originY;
        lastAltZ = altZ;

        if (recording && currentSession != null && !MODE_PDR.equals(currentSession.mode)) {
            if (update.arucoAttempted) {
                currentSession.framesProcessed++;
                if (!update.markers.isEmpty()) currentSession.framesWithMarkers++;
            }
            if (update.fps > 0) {
                fpsSum += update.fps;
                fpsSamples++;
                currentSession.avgFps = fpsSum / fpsSamples;
            }

            boolean poseAdded = appendArPoint(update.timestampNs, mapXY[0], mapXY[1], altZ, mapYaw);
            boolean markerChanged = processArucoDetections(update.timestampNs, mapXY[0], mapXY[1], mapYaw, update.markers);

            if (poseAdded || markerChanged) {
                syncSessionFromGraph();
                updateMap();
            }

            String relocNote = slam.isRelocalizationMode()
                    ? (slam.isRelocalized() ? " · RELOCALIZED (" + slam.getRelocalizationTimeMs() + "ms)" : " · Searching anchor…")
                    : "";
            statusLine.setText((arucoCorrectionEnabled ? "Recording · VIO + ArUco SLAM" : "Recording · VIO-Only Baseline") + relocNote);
        }
    }

    /**
     * Fixed outlier-safe pose filter: rejects sudden VIO tracking jumps (>3.5 m/s) WITHOUT
     * overwriting lastValidX/Y, preventing the single-frame jump bug from corrupting the map.
     */
    private boolean appendArPoint(long timestampNs, double x, double y, double altZ, double yawRad) {
        long now = SystemClock.elapsedRealtime();
        if (!hasValidPose) {
            smoothX = x; smoothY = y;
            lastValidX = x; lastValidY = y;
            lastPoseTime = now;
            consecutiveSpikeRejects = 0;
            hasValidPose = true;
        } else {
            double dt = Math.max(0.05, (now - lastPoseTime) / 1000.0);
            double jump = Math.hypot(x - lastValidX, y - lastValidY);
            if (jump / dt > 3.5 && consecutiveSpikeRejects < 8) {
                consecutiveSpikeRejects++;
                return false; // Reject spike without poisoning lastValidX/Y
            }
            consecutiveSpikeRejects = 0;
            smoothX += 0.65 * (x - smoothX);
            smoothY += 0.65 * (y - smoothY);
            lastValidX = x;
            lastValidY = y;
            lastPoseTime = now;
        }

        long elapsed = Math.max(0L, now - recordingStartElapsed);
        List<SlamGraphOptimizer.PoseNode> nodes = slam.getPoses();
        SlamGraphOptimizer.PoseNode last = nodes.isEmpty() ? null : nodes.get(nodes.size() - 1);
        if (last == null || Math.hypot(smoothX - last.rawX, smoothY - last.rawY) >= 0.03 || now - lastPointTime >= 800) {
            currentSession.stepCount = pdr.getSteps();
            slam.addPose(elapsed, timestampNs, smoothX, smoothY, altZ, yawRad, currentSession.stepCount,
                    arucoCorrectionEnabled ? "VIO_ARUCO" : "VIO_BASE");
            lastPointTime = now;
            return true;
        }
        return false;
    }

    private boolean processArucoDetections(long timestampNs, double camMapX, double camMapY, double camMapYaw,
                                           List<ArucoTracker.Detection> detections) {
        if (detections == null || detections.isEmpty() || slam.getPoses().isEmpty()) return false;
        long elapsed = Math.max(0L, SystemClock.elapsedRealtime() - recordingStartElapsed);
        boolean changed = false;

        for (ArucoTracker.Detection d : detections) {
            currentSession.observations.add(new MarkerObservationLog(
                    elapsed, timestampNs, d.markerId,
                    d.camTx, d.camTy, d.camTz, d.distanceMeters, d.reprojectionErrorPx
            ));
            lastMarkerReproj.put(d.markerId, d.reprojectionErrorPx);

            // Convert world-frame marker position into local horizontal map frame, then into current camera frame
            double[] mMap = toMap(d.worldX, d.worldZ);
            double dxMap = mMap[0] - camMapX;
            double dyMap = mMap[1] - camMapY;
            double c = Math.cos(-camMapYaw), s = Math.sin(-camMapYaw);
            double relX = dxMap * c - dyMap * s;
            double relY = dxMap * s + dyMap * c;
            double relYaw = SlamGraphOptimizer.normalizeAngle((d.worldYaw - originYaw) - camMapYaw);

            boolean updated = slam.addMarkerObservation(
                    d.markerId, relX, relY, d.worldY - originY, relYaw,
                    d.reprojectionErrorPx, elapsed, arucoCorrectionEnabled
            );
            if (updated) changed = true;
        }
        return changed;
    }

    private void syncSessionFromGraph() {
        if (currentSession == null || MODE_PDR.equals(currentSession.mode)) return;
        currentSession.points.clear();
        for (SlamGraphOptimizer.PoseNode n : slam.getPoses()) {
            currentSession.points.add(new TrackPoint(
                    n.elapsedMs, n.timestampNs,
                    n.optX, n.optY, n.rawZ, n.optYaw,
                    n.rawX, n.rawY, n.steps, n.source
            ));
        }
        currentSession.markers.clear();
        for (SlamGraphOptimizer.LandmarkNode lm : slam.getLandmarks()) {
            MarkerPoint mp = new MarkerPoint(
                    lm.markerId, lm.name, lm.x, lm.y, lm.z, lm.yaw, lm.fixedAnchor, lm.firstSeenMs
            );
            mp.sightings = lm.sightings;
            Double rep = lastMarkerReproj.get(lm.markerId);
            mp.lastReprojErrorPx = rep != null ? rep : 0.0;
            currentSession.markers.add(mp);
        }
        currentSession.relocalizationMode = slam.isRelocalizationMode();
        currentSession.relocalized = slam.isRelocalized();
        currentSession.relocalizationTimeMs = slam.getRelocalizationTimeMs();
        currentSession.relocalizationErrorM = slam.getRelocalizationErrorM();
        currentSession.loopClosureCount = slam.getLoopClosureCount();
        currentSession.lastResidualBeforeM = slam.getLastResidualBeforeM();
        currentSession.lastResidualAfterM = slam.getLastResidualAfterM();
    }

    private double[] toMap(double worldX, double worldZ) {
        double dx = worldX - originX, dz = worldZ - originZ;
        double c = Math.cos(originYaw), s = Math.sin(originYaw);
        return new double[]{dx * c - dz * s, -dx * s - dz * c};
    }

    private void onPdrStep(double x, double y, int count) {
        if (!recording || currentSession == null) return;
        currentSession.stepCount = count;
        if (MODE_PDR.equals(currentSession.mode)) {
            long elapsed = SystemClock.elapsedRealtime() - recordingStartElapsed;
            currentSession.points.add(new TrackPoint(elapsed, SystemClock.elapsedRealtimeNanos(), x, y, 0.0, 0.0, x, y, count, "PDR"));
            updateMap();
        }
        refreshStats();
    }

    private void startRecording() {
        if (checkSelfPermission(Manifest.permission.CAMERA) != PackageManager.PERMISSION_GRANTED) {
            requestPermissions(new String[]{Manifest.permission.CAMERA}, CAMERA_REQUEST);
            toast("Allow camera access to start a session"); return;
        }
        if (!cameraReady) { toast("Camera setup is still in progress"); return; }
        if (recording) return;

        String mode = arSession != null
                ? (arucoCorrectionEnabled ? MODE_SLAM : MODE_BASELINE)
                : MODE_PDR;

        currentSession = new MotionSession(mode);
        currentSession.arucoCorrectionEnabled = arucoCorrectionEnabled;
        currentSession.calibrationSnapshot = calibration;

        if (!loadedPriorMarkers.isEmpty()) {
            slam.loadPriorMarkerMap(loadedPriorMarkers);
        } else {
            slam.reset();
        }

        recordingStartElapsed = SystemClock.elapsedRealtime();
        recording = true;
        hasOrigin = false;
        hasValidPose = false;
        consecutiveSpikeRejects = 0;
        lastPointTime = 0;
        fpsSum = 0.0;
        fpsSamples = 0;
        lastMarkerReproj.clear();

        pdr.reset(); pdr.start();
        imuLogger.start();

        syncSessionFromGraph();
        statusLine.setText(mode.equals(MODE_PDR)
                ? "Recording · PDR fallback"
                : (arucoCorrectionEnabled ? "Recording · VIO + ArUco SLAM" : "Recording · VIO-Only Baseline"));
        modeValue.setText(slam.isRelocalizationMode()
                ? "Repeat Run Relocalization · point camera at any saved ArUco anchor"
                : (arucoCorrectionEnabled ? "Hold phone upright · scan ArUco markers (IDs 0–9)" : "VIO-Only Baseline · marker corrections disabled"));
        refreshStats();
        updateMap();
    }

    private void stopRecording() {
        if (!recording) return;
        recording = false;
        pdr.stop();
        imuLogger.stop();
        if (currentSession != null) {
            syncSessionFromGraph();
            currentSession.imuSamples.clear();
            currentSession.imuSamples.addAll(imuLogger.snapshot());
            currentSession.endedAtMs = System.currentTimeMillis();
        }
        statusLine.setText("Session stopped · Save or export JSON/CSV for evaluation");
        if (imuLogger.getDroppedCount() > 0) {
            toast("IMU buffer filled: " + imuLogger.getDroppedCount() + " late samples were not stored (run longer than ~10 min)");
        }
        refreshStats();
        updateMap();
    }

    private void resetSession() {
        if (recording) stopRecording();
        currentSession = null;
        loadedPriorMarkers.clear();
        slam.reset();
        hasOrigin = false;
        hasValidPose = false;
        consecutiveSpikeRejects = 0;
        lastAltZ = 0.0;
        pdr.reset();
        statusLine.setText("Ready for a new indoor SLAM run");
        modeValue.setText(arucoCorrectionEnabled ? "Mode: VIO + ArUco Pose-Graph SLAM" : "Mode: VIO-Only Baseline");
        updateMap();
        refreshStats();
    }

    private void saveCurrentSession() {
        if (recording) stopRecording();
        if (currentSession == null || currentSession.points.isEmpty()) { toast("Record movement before saving"); return; }
        try {
            SessionData.Store.save(this, currentSession);
            toast("Session & ArUco map saved");
        } catch (Exception e) { toast("Save failed: " + e.getLocalizedMessage()); }
    }

    private void showSavedSessions() {
        List<File> files = SessionData.Store.list(this);
        if (files.isEmpty()) { toast("No saved sessions yet"); return; }
        String[] labels = new String[files.size()];
        for (int i = 0; i < files.size(); i++) labels[i] = SessionData.Store.displayName(files.get(i));
        new AlertDialog.Builder(this).setTitle("Load a saved session (Inspect / Export)").setItems(labels, (dialog, which) -> {
            if (recording) stopRecording();
            try {
                currentSession = SessionData.Store.load(files.get(which));
                loadedPriorMarkers.clear();
                statusLine.setText("Loaded saved session (" + currentSession.mode + ")");
                modeValue.setText(String.format(Locale.US, "Loop closures: %d · Detect rate: %.1f%% · Dist: %.2fm",
                        currentSession.loopClosureCount, currentSession.markerDetectionRatePct(), currentSession.distanceMeters()));
                updateMap(); refreshStats();
            } catch (Exception e) { toast("Could not load session file"); }
        }).setNegativeButton("Cancel", null).show();
    }

    /** Loads ONLY the ArUco marker map from a prior session for Experiment 4 (Repeat Run Relocalization). */
    private void showLoadMapForRelocalization() {
        if (recording) { toast("Stop recording before loading a prior map"); return; }
        List<File> files = SessionData.Store.list(this);
        if (files.isEmpty()) { toast("Save a mapping run first to create an ArUco map"); return; }
        String[] labels = new String[files.size()];
        for (int i = 0; i < files.size(); i++) labels[i] = SessionData.Store.displayName(files.get(i));
        new AlertDialog.Builder(this).setTitle("Load Prior ArUco Map (Repeat Run Relocalization)")
                .setItems(labels, (dialog, which) -> {
                    try {
                        MotionSession prior = SessionData.Store.load(files.get(which));
                        if (prior.markers.isEmpty()) {
                            toast("That session has 0 ArUco markers");
                            return;
                        }
                        loadedPriorMarkers = new ArrayList<>();
                        for (MarkerPoint m : prior.markers) {
                            MarkerPoint anchor = new MarkerPoint(m.markerId, m.name, m.xMeters, m.yMeters, m.zMeters, m.yawRad, true, 0L);
                            loadedPriorMarkers.add(anchor);
                        }
                        arucoCorrectionEnabled = true;
                        modeToggleButton.setText("SLAM: VIO+ArUco");
                        currentSession = new MotionSession(MODE_SLAM);
                        currentSession.relocalizationMode = true;
                        currentSession.markers.addAll(loadedPriorMarkers);
                        statusLine.setText("Prior map loaded (" + loadedPriorMarkers.size() + " anchors) · tap START");
                        modeValue.setText("Repeat Run Ready · point at any cyan [A] marker to relocalize");
                        updateMap(); refreshStats();
                    } catch (Exception e) { toast("Could not load marker map"); }
                })
                .setNeutralButton("Clear Loaded Map", (d, w) -> {
                    loadedPriorMarkers.clear();
                    slam.reset();
                    toast("Cleared prior map (back to Mapping Mode)");
                    updateMap(); refreshStats();
                })
                .setNegativeButton("Cancel", null).show();
    }

    private void showCameraCalibrationDialog() {
        ScrollView sv = new ScrollView(this);
        LinearLayout form = new LinearLayout(this);
        form.setOrientation(LinearLayout.VERTICAL);
        form.setPadding(dp(20), dp(10), dp(20), dp(10));
        sv.addView(form);

        form.addView(text("Current Source: " + calibration.source + " (" + calibration.imageWidth + "x" + calibration.imageHeight + ")", 12, mint, true), margin(0, 0, 0, 8));
        form.addView(text("Enter OpenCV chessboard calibration parameters or leave unchecked to use ARCore live intrinsics.", 11, muted, false), margin(0, 0, 0, 10));

        CheckBox useCustom = new CheckBox(this);
        useCustom.setText("Use Custom Calibrated Intrinsics");
        useCustom.setChecked(calibration.useCustomCalibration);
        form.addView(useCustom);

        EditText etFx = numberField("fx (pixels)", String.format(Locale.US, "%.2f", calibration.fx));
        EditText etFy = numberField("fy (pixels)", String.format(Locale.US, "%.2f", calibration.fy));
        EditText etCx = numberField("cx (pixels)", String.format(Locale.US, "%.2f", calibration.cx));
        EditText etCy = numberField("cy (pixels)", String.format(Locale.US, "%.2f", calibration.cy));
        EditText etK1 = numberField("k1 (radial dist)", String.format(Locale.US, "%.5f", calibration.k1));
        EditText etK2 = numberField("k2 (radial dist)", String.format(Locale.US, "%.5f", calibration.k2));
        EditText etMarkerMm = numberField("ArUco square size (mm, default 120)", String.format(Locale.US, "%.1f", calibration.markerSizeMeters * 1000.0));

        form.addView(etFx); form.addView(etFy); form.addView(etCx); form.addView(etCy);
        form.addView(etK1); form.addView(etK2); form.addView(etMarkerMm);

        new AlertDialog.Builder(this).setTitle("Camera Calibration & Marker Size").setView(sv)
                .setPositiveButton("Save", (d, w) -> {
                    try {
                        calibration.useCustomCalibration = useCustom.isChecked();
                        calibration.fx = Double.parseDouble(etFx.getText().toString().trim());
                        calibration.fy = Double.parseDouble(etFy.getText().toString().trim());
                        calibration.cx = Double.parseDouble(etCx.getText().toString().trim());
                        calibration.cy = Double.parseDouble(etCy.getText().toString().trim());
                        calibration.k1 = Double.parseDouble(etK1.getText().toString().trim());
                        calibration.k2 = Double.parseDouble(etK2.getText().toString().trim());
                        double mm = Double.parseDouble(etMarkerMm.getText().toString().trim());
                        if (mm < 20 || mm > 500) throw new NumberFormatException();
                        calibration.markerSizeMeters = mm / 1000.0;
                        calibration.save(this);
                        toast("Calibration saved (" + calibration.source + ")");
                    } catch (Exception e) {
                        toast("Invalid calibration numbers");
                    }
                })
                .setNegativeButton("Cancel", null).show();
    }

    private EditText numberField(String hint, String value) {
        EditText et = new EditText(this);
        et.setSingleLine(true);
        et.setInputType(android.text.InputType.TYPE_CLASS_NUMBER | android.text.InputType.TYPE_NUMBER_FLAG_DECIMAL | android.text.InputType.TYPE_NUMBER_FLAG_SIGNED);
        et.setHint(hint);
        et.setText(value);
        return et;
    }

    private void exportSession(String type) {
        if (recording) stopRecording();
        if (currentSession == null || currentSession.points.isEmpty()) { toast("Record or load a route before exporting"); return; }
        exportExtension = type;
        exportMime = type.equals("csv") ? "text/csv" : "application/json";
        exportText = type.equals("csv") ? SessionData.Store.toCsv(currentSession) : SessionData.Store.toJson(currentSession);
        String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date(currentSession.startedAtMs));
        String tag = currentSession.arucoCorrectionEnabled ? "slam" : "baseline";
        Intent intent = new Intent(Intent.ACTION_CREATE_DOCUMENT);
        intent.addCategory(Intent.CATEGORY_OPENABLE);
        intent.setType(exportMime);
        intent.putExtra(Intent.EXTRA_TITLE, "ie415_" + tag + "_" + stamp + "." + type);
        startActivityForResult(intent, EXPORT_REQUEST);
    }

    @Override protected void onActivityResult(int requestCode, int resultCode, Intent data) {
        super.onActivityResult(requestCode, resultCode, data);
        if (requestCode == EXPORT_REQUEST && resultCode == Activity.RESULT_OK && data != null && data.getData() != null) {
            Uri uri = data.getData();
            try (java.io.OutputStream out = getContentResolver().openOutputStream(uri)) {
                if (out == null) throw new java.io.IOException("No output stream");
                out.write(exportText.getBytes(java.nio.charset.StandardCharsets.UTF_8));
                toast(exportExtension.toUpperCase(Locale.US) + " exported");
            } catch (Exception e) { toast("Export failed: " + e.getLocalizedMessage()); }
        }
    }

    private void showCalibration() {
        LinearLayout form = new LinearLayout(this); form.setOrientation(LinearLayout.VERTICAL); form.setPadding(dp(20), dp(8), dp(20), 0);
        form.addView(text("Walk a measured distance and enter step count (only used for PDR fallback).", 13, muted, false), margin(0, 0, 0, 10));
        EditText distance = numberField("Distance in metres (e.g. 10)", "10");
        EditText count = numberField("Number of steps (e.g. 14)", "");
        form.addView(distance); form.addView(count);
        new AlertDialog.Builder(this).setTitle("Calibrate PDR step length").setView(form)
                .setPositiveButton("Save", (dialog, which) -> {
                    try {
                        double meters = Double.parseDouble(distance.getText().toString().trim());
                        int steps = Integer.parseInt(count.getText().toString().trim());
                        if (meters < 1 || meters > 100 || steps < 2) throw new NumberFormatException();
                        float stride = (float) (meters / steps);
                        if (stride < 0.35 || stride > 1.30) throw new NumberFormatException();
                        pdr.setStrideMeters(stride);
                        toast("PDR stride updated to " + String.format(Locale.US, "%.2f m", stride));
                    } catch (Exception e) { toast("Enter valid distance and step count"); }
                }).setNegativeButton("Cancel", null).show();
    }

    private void showMarkerGuide() {
        new AlertDialog.Builder(this).setTitle("IE415 ArUco & Experiment Guide")
                .setMessage(
                        "1. Print PRINT-ARUCO-10-MARKERS-A4.pdf at 100% / Actual Size (each ArUco square = 120 mm, IDs 0–9).\n\n" +
                        "2. Tape 6–10 markers flat on room walls at chest/eye height (1.2–1.6 m). Measure their positions for ground truth.\n\n" +
                        "3. Always hold the phone UPRIGHT facing walls/markers (never point straight down at the floor).\n\n" +
                        "4. Experiments:\n" +
                        "  • Simple & Closed-loop: Tap START in SLAM mode (records both raw VIO baseline & ArUco SLAM).\n" +
                        "  • Repeat Run (Exp 4): Tap SAVE after Run 1, then tap LOAD MAP (RELOC) and START Run 2.\n" +
                        "  • Export JSON and run tools/evaluate_slam.py for all Section 9 metrics & plots."
                )
                .setPositiveButton("Got it", null).show();
    }

    private void refreshStats() {
        MotionSession session = currentSession;
        long elapsed = session == null ? 0 : (recording ? SystemClock.elapsedRealtime() - recordingStartElapsed : session.durationMs());
        timeValue.setText(String.format(Locale.US, "%02d:%02d", elapsed / 60_000, (elapsed / 1000) % 60));
        stepsValue.setText(String.valueOf(session == null ? 0 : session.stepCount));
        distanceValue.setText(String.format(Locale.US, "%.2f m", session == null ? 0 : session.distanceMeters()));
        int markerCount = session == null ? 0 : session.markers.size();
        markersValue.setText(String.valueOf(markerCount));
        markerBadge.setText(markerCount + " ARUCO");

        int lc = session != null ? session.loopClosureCount : 0;
        double lcRes = session != null ? session.lastResidualAfterM : 0.0;
        double detPct = session != null ? session.markerDetectionRatePct() : 0.0;
        diagLine.setText(String.format(Locale.US,
                "FPS: %.0f · IMU: %.0f Hz · LC: %d (%.2fm) · Det: %.0f%% · Alt Z: %.2fm",
                latestFps, imuLogger.getRateHz(), lc, lcRes, detPct, lastAltZ));

        saveButton.setEnabled(session != null && !session.points.isEmpty());
        loadButton.setEnabled(true);
        startButton.setEnabled(!recording && cameraReady && checkSelfPermission(Manifest.permission.CAMERA) == PackageManager.PERMISSION_GRANTED);
        stopButton.setEnabled(recording);
        modeToggleButton.setEnabled(!recording);
        relocMapButton.setEnabled(!recording);
        updateButtonAppearance(startButton);
        updateButtonAppearance(stopButton);
        updateButtonAppearance(saveButton);
        updateButtonAppearance(modeToggleButton);
        updateButtonAppearance(relocMapButton);
    }

    private void updateMap() {
        if (mapView != null) {
            mapView.setData(
                    currentSession == null ? new ArrayList<>() : currentSession.points,
                    currentSession == null ? new ArrayList<>() : currentSession.markers,
                    arucoCorrectionEnabled
            );
        }
        refreshStats();
    }

    private void showPermissionHelp() {
        statusLine.setText("Allow camera access in Android settings to start tracking");
        cameraStatus.setText("Camera permission is required");
    }

    @Override protected void onResume() {
        super.onResume(); resumed = true;
        if (arPreview != null) arPreview.onResume();
        if (checkSelfPermission(Manifest.permission.CAMERA) == PackageManager.PERMISSION_GRANTED) prepareArCore();
    }

    @Override protected void onPause() {
        resumed = false;
        if (recording) stopRecording();
        if (arSession != null) try { arSession.pause(); } catch (Exception ignored) { }
        if (arPreview != null) arPreview.onPause();
        if (fallbackPreview != null) fallbackPreview.stopPreview();
        super.onPause();
    }

    @Override protected void onDestroy() {
        handler.removeCallbacks(ticker);
        if (pdr != null) pdr.stop();
        if (imuLogger != null) imuLogger.stop();
        if (arSession != null) { try { arSession.close(); } catch (Exception ignored) { } arSession = null; }
        super.onDestroy();
    }

    @Override public void onRequestPermissionsResult(int requestCode, String[] permissions, int[] grants) {
        super.onRequestPermissionsResult(requestCode, permissions, grants);
        if (requestCode == CAMERA_REQUEST) {
            if (grants.length > 0 && grants[0] == PackageManager.PERMISSION_GRANTED) prepareArCore();
            else showPermissionHelp();
        }
    }

    private LinearLayout card() { LinearLayout v = new LinearLayout(this); v.setOrientation(LinearLayout.VERTICAL); v.setBackground(rounded(surface, 16)); return v; }
    private LinearLayout row() { LinearLayout v = new LinearLayout(this); v.setOrientation(LinearLayout.HORIZONTAL); v.setGravity(Gravity.CENTER_VERTICAL); return v; }
    private TextView text(String value, float size, int color, boolean bold) {
        TextView v = new TextView(this); v.setText(value); v.setTextSize(size); v.setTextColor(color); v.setIncludeFontPadding(false);
        if (bold) v.setTypeface(Typeface.create("sans-serif-medium", Typeface.NORMAL), Typeface.BOLD);
        return v;
    }
    private TextView pill(String value, int color) {
        TextView v = text(value, 8, color, true); v.setBackground(rounded(Color.argb(35, Color.red(color), Color.green(color), Color.blue(color)), 40));
        v.setPadding(dp(8), dp(5), dp(8), dp(5)); return v;
    }
    private View space(int width) { View v = new View(this); v.setLayoutParams(new LinearLayout.LayoutParams(dp(width), 1)); return v; }
    private LinearLayout.LayoutParams margin(int left, int top, int right, int bottom) {
        LinearLayout.LayoutParams p = new LinearLayout.LayoutParams(-1, -2); p.setMargins(left, top, right, bottom); return p;
    }
    private LinearLayout.LayoutParams weightedButton() { LinearLayout.LayoutParams p = new LinearLayout.LayoutParams(0, dp(40), 1); p.setMargins(dp(3), 0, dp(3), 0); return p; }
    private TextView action(String label, boolean primary, Runnable click) {
        TextView v = text(label, 9.5f, primary ? ink : white, true); v.setGravity(Gravity.CENTER); v.setMaxLines(1);
        v.setPadding(dp(3), 0, dp(3), 0); v.setBackground(rounded(primary ? mint : raised, 10)); v.setClickable(true); v.setFocusable(true);
        v.setOnClickListener(view -> click.run()); return v;
    }
    private void updateButtonAppearance(TextView button) { if (button != null) button.setAlpha(button.isEnabled() ? 1f : 0.42f); }
    private View separator() { View v = new View(this); v.setBackgroundColor(0xff334650); v.setLayoutParams(new LinearLayout.LayoutParams(dp(1), dp(28))); return v; }
    private Stat stat(String label, String value) {
        LinearLayout col = new LinearLayout(this); col.setOrientation(LinearLayout.VERTICAL); col.setGravity(Gravity.CENTER); col.setPadding(dp(2), dp(3), dp(2), dp(3));
        col.addView(text(label, 8, muted, true), new LinearLayout.LayoutParams(-2, -2));
        TextView v = text(value, 12.5f, white, true); v.setPadding(0, dp(6), 0, 0); col.addView(v); return new Stat(col, v);
    }
    private static final class Stat { final View view; final TextView value; Stat(View view, TextView value) { this.view = view; this.value = value; } }
    private GradientDrawable rounded(int color, int radius) { GradientDrawable d = new GradientDrawable(); d.setColor(color); d.setCornerRadius(dp(radius)); return d; }
    private int dp(float value) { return (int) (value * getResources().getDisplayMetrics().density + 0.5f); }
    private void toast(String message) { Toast.makeText(this, message, Toast.LENGTH_SHORT).show(); }
}
