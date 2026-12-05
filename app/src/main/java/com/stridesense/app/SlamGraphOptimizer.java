package com.stridesense.app;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * 2D SE(2) Pose-Graph & ArUco Landmark Optimizer for IE415 Visual-Inertial SLAM.
 *
 * Minimizes:
 *   sum_k || r_VIO(X_k, X_{k+1}) ||^2_{Sigma_k}
 * + sum_{(k,i)} || r_marker(X_k, L_i, z_{ki}) ||^2_{Lambda_{ki}}
 *
 * Features:
 * 1. Joint optimization of platform poses X_k = (x, y, yaw) and marker landmarks L_i.
 * 2. Loop-closure detection and residual tracking (before vs after optimization).
 * 3. Persistent marker-map relocalization (Experiment 4: Repeat Run) using fixed anchors.
 * 4. Parallel tracking of uncorrected raw VIO baseline vs ArUco-corrected SLAM trajectory.
 */
final class SlamGraphOptimizer {
    static final class PoseNode {
        final int index;
        final long elapsedMs;
        final long timestampNs;
        // Raw uncorrected VIO pose (baseline)
        final double rawX, rawY, rawZ, rawYaw;
        // Optimized SLAM pose
        double optX, optY, optYaw;
        int steps;
        String source;

        PoseNode(int index, long elapsedMs, long timestampNs,
                 double rawX, double rawY, double rawZ, double rawYaw,
                 double optX, double optY, double optYaw, int steps, String source) {
            this.index = index;
            this.elapsedMs = elapsedMs;
            this.timestampNs = timestampNs;
            this.rawX = rawX;
            this.rawY = rawY;
            this.rawZ = rawZ;
            this.rawYaw = rawYaw;
            this.optX = optX;
            this.optY = optY;
            this.optYaw = optYaw;
            this.steps = steps;
            this.source = source;
        }
    }

    static final class OdomEdge {
        final int fromIdx, toIdx;
        final double localDx, localDy, dYaw; // Relative increment in fromIdx's local frame

        OdomEdge(int fromIdx, int toIdx, double localDx, double localDy, double dYaw) {
            this.fromIdx = fromIdx;
            this.toIdx = toIdx;
            this.localDx = localDx;
            this.localDy = localDy;
            this.dYaw = dYaw;
        }
    }

    static final class LandmarkNode {
        final int markerId;
        final String name;
        double x, y, z, yaw;
        final boolean fixedAnchor; // True when loaded from a previous map for Repeat Run relocalization
        long firstSeenMs;
        int sightings;

        LandmarkNode(int markerId, double x, double y, double z, double yaw, boolean fixedAnchor, long firstSeenMs) {
            this.markerId = markerId;
            this.name = "AR-" + markerId;
            this.x = x;
            this.y = y;
            this.z = z;
            this.yaw = yaw;
            this.fixedAnchor = fixedAnchor;
            this.firstSeenMs = firstSeenMs;
            this.sightings = fixedAnchor ? 0 : 1;
        }
    }

    static final class MarkerFactor {
        final int poseIdx;
        final int markerId;
        // Marker position in platform pose frame (dx, dy)
        final double relX, relY;
        final double weight;

        MarkerFactor(int poseIdx, int markerId, double relX, double relY, double weight) {
            this.poseIdx = poseIdx;
            this.markerId = markerId;
            this.relX = relX;
            this.relY = relY;
            this.weight = weight;
        }
    }

    private final List<PoseNode> poses = new ArrayList<>();
    private final List<OdomEdge> odomEdges = new ArrayList<>();
    private final Map<Integer, LandmarkNode> landmarks = new HashMap<>();
    private final List<MarkerFactor> markerFactors = new ArrayList<>();
    private final Map<Integer, Long> lastSightingTimeMs = new HashMap<>();

    // Alignment from local VIO frame to global/saved map frame (SE(2): tx, ty, dYaw)
    private double alignX = 0.0, alignY = 0.0, alignYaw = 0.0;
    private boolean relocalizationMode = false;
    private boolean relocalized = false;
    private long relocalizationTimeMs = -1L;
    private double relocalizationErrorM = 0.0;

    // Loop closure diagnostics
    private int loopClosureCount = 0;
    private double lastResidualBeforeM = 0.0;
    private double lastResidualAfterM = 0.0;
    private double totalCorrectionAppliedM = 0.0;

    void reset() {
        poses.clear();
        odomEdges.clear();
        landmarks.clear();
        markerFactors.clear();
        lastSightingTimeMs.clear();
        alignX = 0.0;
        alignY = 0.0;
        alignYaw = 0.0;
        relocalizationMode = false;
        relocalized = false;
        relocalizationTimeMs = -1L;
        relocalizationErrorM = 0.0;
        loopClosureCount = 0;
        lastResidualBeforeM = 0.0;
        lastResidualAfterM = 0.0;
        totalCorrectionAppliedM = 0.0;
    }

    /** Loads a previously saved marker map as fixed anchors for Repeat Run relocalization (Experiment 4). */
    void loadPriorMarkerMap(List<SessionData.MarkerPoint> priorMarkers) {
        reset();
        if (priorMarkers == null || priorMarkers.isEmpty()) return;
        for (SessionData.MarkerPoint m : priorMarkers) {
            int id = m.markerId >= 0 ? m.markerId : parseMarkerId(m.name);
            if (id < 0) continue;
            landmarks.put(id, new LandmarkNode(id, m.xMeters, m.yMeters, m.zMeters, m.yawRad, true, 0L));
        }
        relocalizationMode = !landmarks.isEmpty();
    }

    boolean isRelocalizationMode() { return relocalizationMode; }
    boolean isRelocalized() { return relocalized; }
    long getRelocalizationTimeMs() { return relocalizationTimeMs; }
    double getRelocalizationErrorM() { return relocalizationErrorM; }
    int getLoopClosureCount() { return loopClosureCount; }
    double getLastResidualBeforeM() { return lastResidualBeforeM; }
    double getLastResidualAfterM() { return lastResidualAfterM; }
    double getTotalCorrectionAppliedM() { return totalCorrectionAppliedM; }
    List<PoseNode> getPoses() { return poses; }
    List<LandmarkNode> getLandmarks() { return new ArrayList<>(landmarks.values()); }

    /** Appends a new keyframe pose from VIO (or PDR). */
    PoseNode addPose(long elapsedMs, long timestampNs, double rawX, double rawY, double rawZ, double rawYaw,
                     int steps, String source) {
        double c = Math.cos(alignYaw), s = Math.sin(alignYaw);
        double optX, optY, optYaw;

        if (poses.isEmpty()) {
            optX = alignX + rawX * c - rawY * s;
            optY = alignY + rawX * s + rawY * c;
            optYaw = normalizeAngle(rawYaw + alignYaw);
        } else {
            PoseNode prev = poses.get(poses.size() - 1);
            // Compute local odometry increment in prev's raw frame
            double dxRaw = rawX - prev.rawX;
            double dyRaw = rawY - prev.rawY;
            double cp = Math.cos(-prev.rawYaw), sp = Math.sin(-prev.rawYaw);
            double localDx = dxRaw * cp - dyRaw * sp;
            double localDy = dxRaw * sp + dyRaw * cp;
            double dYaw = normalizeAngle(rawYaw - prev.rawYaw);

            // Propagate optimized pose using the same local odometry increment
            double co = Math.cos(prev.optYaw), so = Math.sin(prev.optYaw);
            optX = prev.optX + localDx * co - localDy * so;
            optY = prev.optY + localDx * so + localDy * co;
            optYaw = normalizeAngle(prev.optYaw + dYaw);

            odomEdges.add(new OdomEdge(prev.index, poses.size(), localDx, localDy, dYaw));
        }

        PoseNode node = new PoseNode(poses.size(), elapsedMs, timestampNs,
                rawX, rawY, rawZ, rawYaw, optX, optY, optYaw, steps, source);
        poses.add(node);
        return node;
    }

    /**
     * Incorporates an ArUco marker observation at the latest keyframe pose.
     *
     * @param markerId           ArUco dictionary ID
     * @param relX               Marker X in current platform frame (metres)
     * @param relY               Marker Y in current platform frame (metres)
     * @param obsWorldZ          Marker height in world frame (metres)
     * @param obsYaw             Marker yaw in platform frame (rad)
     * @param reprojErrorPx      OpenCV PnP reprojection error (px)
     * @param elapsedMs          Elapsed recording time (ms)
     * @param applyCorrection    True in VIO+ArUco SLAM mode, false in VIO-Only Baseline mode
     * @return true if map or trajectory was updated
     */
    boolean addMarkerObservation(int markerId, double relX, double relY, double obsWorldZ, double obsYaw,
                                 double reprojErrorPx, long elapsedMs, boolean applyCorrection) {
        if (poses.isEmpty()) return false;
        PoseNode curr = poses.get(poses.size() - 1);
        double co = Math.cos(curr.optYaw), so = Math.sin(curr.optYaw);
        double predMarkerX = curr.optX + relX * co - relY * so;
        double predMarkerY = curr.optY + relX * so + relY * co;

        LandmarkNode lm = landmarks.get(markerId);
        double weight = 1.0 / Math.max(0.25, reprojErrorPx * reprojErrorPx);

        if (lm == null) {
            // First time seeing this ArUco landmark -> initialize its global pose W_T_Mi = W_T_Ck * Ck_T_Mi
            lm = new LandmarkNode(markerId, predMarkerX, predMarkerY, obsWorldZ,
                    normalizeAngle(curr.optYaw + obsYaw), false, elapsedMs);
            landmarks.put(markerId, lm);
            lastSightingTimeMs.put(markerId, elapsedMs);
            markerFactors.add(new MarkerFactor(curr.index, markerId, relX, relY, weight));
            return true;
        }

        // Throttle repeated factors for the same marker to avoid over-weighting static dwell
        Long lastSeen = lastSightingTimeMs.get(markerId);
        boolean isRevisit = (lastSeen == null) || (elapsedMs - lastSeen >= 1500L);
        if (!isRevisit) return false;

        lm.sightings++;
        lastSightingTimeMs.put(markerId, elapsedMs);
        if (lm.firstSeenMs == 0L) lm.firstSeenMs = elapsedMs;

        // If we are in Repeat Run Relocalization Mode and haven't relocalized yet,
        // compute rigid SE(2) transform W_T_L = W_T_Mi * (L_T_Mi)^(-1)
        if (relocalizationMode && !relocalized && lm.fixedAnchor && applyCorrection) {
            double errBefore = Math.hypot(lm.x - predMarkerX, lm.y - predMarkerY);
            double shiftX = lm.x - predMarkerX;
            double shiftY = lm.y - predMarkerY;
            alignX += shiftX;
            alignY += shiftY;
            for (PoseNode p : poses) {
                p.optX += shiftX;
                p.optY += shiftY;
            }
            relocalized = true;
            relocalizationTimeMs = elapsedMs;
            relocalizationErrorM = errBefore;
            lastResidualBeforeM = errBefore;
            lastResidualAfterM = 0.0;
            markerFactors.add(new MarkerFactor(curr.index, markerId, relX, relY, weight * 2.0));
            return true;
        }

        // Record loop-closure factor
        markerFactors.add(new MarkerFactor(curr.index, markerId, relX, relY, weight));
        if (!applyCorrection) return true;

        // Measure pre-optimization loop-closure residual
        double residualBefore = Math.hypot(lm.x - predMarkerX, lm.y - predMarkerY);
        if (residualBefore < 0.005) return true; // Already tightly aligned

        double prevTipX = curr.optX, prevTipY = curr.optY;
        optimizeGraph(18);
        double coAfter = Math.cos(curr.optYaw), soAfter = Math.sin(curr.optYaw);
        double afterX = curr.optX + relX * coAfter - relY * soAfter;
        double afterY = curr.optY + relX * soAfter + relY * coAfter;
        double residualAfter = Math.hypot(lm.x - afterX, lm.y - afterY);

        loopClosureCount++;
        lastResidualBeforeM = residualBefore;
        lastResidualAfterM = residualAfter;
        totalCorrectionAppliedM += Math.hypot(curr.optX - prevTipX, curr.optY - prevTipY);
        return true;
    }

    /**
     * Damped iterative SE(2) pose-graph relaxation minimizing odometry + ArUco landmark residuals.
     * Anchor pose 0 is fixed during mapping unless fixed anchor markers exist (relocalization mode).
     */
    private void optimizeGraph(int iterations) {
        int n = poses.size();
        if (n < 2 || markerFactors.isEmpty()) return;

        boolean hasFixedAnchors = false;
        for (LandmarkNode lm : landmarks.values()) {
            if (lm.fixedAnchor) { hasFixedAnchors = true; break; }
        }

        double[] accX = new double[n];
        double[] accY = new double[n];
        double[] accW = new double[n];

        for (int iter = 0; iter < iterations; iter++) {
            for (int i = 0; i < n; i++) {
                accX[i] = 0.0;
                accY[i] = 0.0;
                accW[i] = 0.0;
            }

            // 1. Odometry smoothness factors (preserve local VIO geometry)
            double wOdom = 1.0;
            for (OdomEdge e : odomEdges) {
                PoseNode a = poses.get(e.fromIdx);
                PoseNode b = poses.get(e.toIdx);
                double ca = Math.cos(a.optYaw), sa = Math.sin(a.optYaw);
                double predBx = a.optX + e.localDx * ca - e.localDy * sa;
                double predBy = a.optY + e.localDx * sa + e.localDy * ca;

                double ex = predBx - b.optX;
                double ey = predBy - b.optY;

                // Distribute correction symmetrically along the chain
                if (e.fromIdx > 0 || hasFixedAnchors) {
                    accX[e.fromIdx] -= 0.5 * wOdom * ex;
                    accY[e.fromIdx] -= 0.5 * wOdom * ey;
                    accW[e.fromIdx] += 0.5 * wOdom;
                }
                accX[e.toIdx] += 0.5 * wOdom * ex;
                accY[e.toIdx] += 0.5 * wOdom * ey;
                accW[e.toIdx] += 0.5 * wOdom;
            }

            // 2. ArUco landmark factors (pull pose and landmark into consistency)
            for (MarkerFactor f : markerFactors) {
                LandmarkNode lm = landmarks.get(f.markerId);
                if (lm == null) continue;
                PoseNode p = poses.get(f.poseIdx);
                double cp = Math.cos(p.optYaw), sp = Math.sin(p.optYaw);
                double predMx = p.optX + f.relX * cp - f.relY * sp;
                double predMy = p.optY + f.relX * sp + f.relY * cp;

                double errX = lm.x - predMx;
                double errY = lm.y - predMy;
                double wMarker = Math.min(4.0, 2.0 * f.weight);

                if (f.poseIdx > 0 || hasFixedAnchors) {
                    accX[f.poseIdx] += wMarker * errX;
                    accY[f.poseIdx] += wMarker * errY;
                    accW[f.poseIdx] += wMarker;
                }
                if (!lm.fixedAnchor) {
                    lm.x -= 0.15 * errX;
                    lm.y -= 0.15 * errY;
                }
            }

            // 3. Apply damped position update
            double damping = 0.65;
            for (int i = 0; i < n; i++) {
                if (i == 0 && !hasFixedAnchors) continue;
                if (accW[i] > 1e-6) {
                    poses.get(i).optX += damping * (accX[i] / accW[i]);
                    poses.get(i).optY += damping * (accY[i] / accW[i]);
                }
            }
        }
    }

    static double normalizeAngle(double a) {
        while (a > Math.PI) a -= 2.0 * Math.PI;
        while (a < -Math.PI) a += 2.0 * Math.PI;
        return a;
    }

    private static int parseMarkerId(String name) {
        if (name == null) return -1;
        String digits = name.replaceAll("[^0-9]", "");
        if (digits.isEmpty()) return -1;
        try { return Integer.parseInt(digits); } catch (NumberFormatException e) { return -1; }
    }
}
