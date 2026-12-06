package com.stridesense.app;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * 2D SE(2) pose-graph + ArUco landmark optimizer (non-linear least squares).
 *
 * State:   X_k = (x, y, yaw) for a sub-sampled set of keyframes,  L_i = (x, y) for every marker.
 * Factors: odometry   r_odom(X_a, X_b)  = [ R(yaw_a)^T (t_b - t_a) - d_ab ,  wrap(yaw_b - yaw_a - dyaw_ab) ]
 *          marker     r_mk(X_k, L_i)    =   R(yaw_k)^T (L_i - t_k) - z_ki          (Huber-robustified)
 *          prior      weak prior on the first pose only when it is not the gauge anchor.
 * Solver:  Levenberg-Marquardt with a dense Cholesky solve of the normal equations
 *          (H + lambda*diag(H)) delta = -J^T r. Every residual is whitened by its own sigma.
 *
 *   min  sum_k || r_odom ||^2_{Sigma_k}  +  sum_(k,i) rho( || r_marker ||_{Lambda_ki} )
 *
 * Gauge: pose 0 is held fixed when no prior map exists. In relocalization mode the anchor
 * landmarks loaded from the saved map are held fixed and pose 0 is free.
 *
 * Between solved keyframes the remaining (non-keyframe) poses are re-generated from the
 * recorded odometry increments, with the keyframe discrepancy distributed linearly, so the
 * exported trajectory stays continuous. The public API is unchanged from the earlier version.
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
        final double reprojErrorPx;

        MarkerFactor(int poseIdx, int markerId, double relX, double relY, double reprojErrorPx) {
            this.poseIdx = poseIdx;
            this.markerId = markerId;
            this.relX = relX;
            this.relY = relY;
            this.reprojErrorPx = reprojErrorPx;
        }
    }

    // ---- Noise model (metres / radians). Odometry weights chosen from a small sweep on sim/SlamSimulation.java ----
    static final int MAX_KEYFRAMES = 120;        // bounds the dense solve (about 400 unknowns worst case)
    static final int MAX_LM_ITERATIONS = 15;
    // Odometry sigma grows with distance travelled and turning (VIO drift is roughly 1 percent of path length).
    static final double ODOM_SIGMA_T_BASE = 0.005, ODOM_SIGMA_T_PER_M = 0.015;
    static final double ODOM_SIGMA_YAW_BASE = 0.005, ODOM_SIGMA_YAW_PER_SQRT_M = 0.012, ODOM_SIGMA_YAW_PER_RAD = 0.05;
    // Marker sigma grows with range (PnP depth error grows roughly with distance).
    static final double MARKER_SIGMA_BASE = 0.02, MARKER_SIGMA_PER_M = 0.03;
    static final double HUBER_DELTA = 2.5;       // in whitened units (about 2.5 sigma)
    static final double REVISIT_MIN_INTERVAL_MS = 1500.0;

    private final List<PoseNode> poses = new ArrayList<>();
    private final List<OdomEdge> odomEdges = new ArrayList<>();
    private final Map<Integer, LandmarkNode> landmarks = new HashMap<>();
    private final List<MarkerFactor> markerFactors = new ArrayList<>();
    private final Map<Integer, Long> lastSightingTimeMs = new HashMap<>();

    // Alignment from local VIO frame to global/saved map frame (translation applied at relocalization)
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
    private int lastSolveIterations = 0;
    private double lastSolveCostBefore = 0.0, lastSolveCostAfter = 0.0;
    private long lastSolveMicros = 0L;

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
        lastSolveIterations = 0;
        lastSolveCostBefore = 0.0;
        lastSolveCostAfter = 0.0;
        lastSolveMicros = 0L;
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
    int getLastSolveIterations() { return lastSolveIterations; }
    double getLastSolveCostBefore() { return lastSolveCostBefore; }
    double getLastSolveCostAfter() { return lastSolveCostAfter; }
    long getLastSolveMicros() { return lastSolveMicros; }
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
            // Local odometry increment in prev's raw frame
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
     * @param obsYaw             Marker yaw in platform frame (rad); stored with the landmark, not used as a constraint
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

        if (lm == null) {
            // First sighting: W_T_Mi = W_T_Ck * Ck_T_Mi (position part). Residual of this factor is zero by construction.
            lm = new LandmarkNode(markerId, predMarkerX, predMarkerY, obsWorldZ,
                    normalizeAngle(curr.optYaw + obsYaw), false, elapsedMs);
            landmarks.put(markerId, lm);
            lastSightingTimeMs.put(markerId, elapsedMs);
            markerFactors.add(new MarkerFactor(curr.index, markerId, relX, relY, reprojErrorPx));
            return true;
        }

        // Throttle repeated factors for the same marker so static dwell does not over-weight it
        Long lastSeen = lastSightingTimeMs.get(markerId);
        boolean isRevisit = (lastSeen == null) || (elapsedMs - lastSeen >= (long) REVISIT_MIN_INTERVAL_MS);
        if (!isRevisit) return false;

        lm.sightings++;
        lastSightingTimeMs.put(markerId, elapsedMs);
        if (lm.firstSeenMs == 0L) lm.firstSeenMs = elapsedMs;

        // Repeat run: first sighting of a saved anchor snaps the new run's frame onto the saved map
        // (translation), then the graph solve below refines translation AND rotation.
        boolean justRelocalized = false;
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
            for (LandmarkNode other : landmarks.values()) {
                if (!other.fixedAnchor) {
                    other.x += shiftX;
                    other.y += shiftY;
                }
            }
            relocalized = true;
            justRelocalized = true;
            relocalizationTimeMs = elapsedMs;
            relocalizationErrorM = errBefore;   // = size of the offset that was corrected
            lastResidualBeforeM = errBefore;
            lastResidualAfterM = 0.0;
        }

        markerFactors.add(new MarkerFactor(curr.index, markerId, relX, relY, reprojErrorPx));
        if (!applyCorrection) return true;

        if (justRelocalized) {
            // Snap already zeroed this factor; refine with the full graph once enough structure exists.
            if (poses.size() >= 2) optimizeGraph();
            return true;
        }

        double residualBefore = Math.hypot(lm.x - predMarkerX, lm.y - predMarkerY);
        if (residualBefore < 0.005) return true; // Already tightly aligned

        double prevTipX = curr.optX, prevTipY = curr.optY;
        optimizeGraph();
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

    // =====================================================================================
    //  Non-linear least squares (Levenberg-Marquardt) over keyframes + landmarks
    // =====================================================================================

    private static final class Compose {
        double x, y, th;
        Compose(double x, double y, double th) { this.x = x; this.y = y; this.th = th; }
        /** this = this (+) (dx,dy,dth)  (SE(2) composition, increment expressed in this frame) */
        void append(double dx, double dy, double dth) {
            double c = Math.cos(th), s = Math.sin(th);
            x += c * dx - s * dy;
            y += s * dx + c * dy;
            th += dth;
        }
    }

    /** Problem description built from the current graph. */
    private final class Problem {
        int[] kf;                 // keyframe pose indices (ascending), kf[0]=0, last = n-1
        int[] anchorOf;           // for every pose i: index into kf of the keyframe it hangs on (preceding or equal)
        double[] relX, relY, relTh; // pose i expressed in its anchor keyframe's frame
        int[] poseVar;            // start index in the state vector for keyframe j, or -1 if fixed
        Map<Integer, Integer> lmVar = new HashMap<>(); // markerId -> state index (x,y) for free landmarks
        int dim;
        // odometry between consecutive keyframes
        double[] odDx, odDy, odDth, odSigT, odSigTh;
        // marker factors transferred to keyframes
        int mfCount;
        int[] mfKf, mfMarker;
        double[] mfZx, mfZy, mfSig;
        boolean poseZeroFree;
        double p0x, p0y, p0th;
    }

    private Problem build() {
        int n = poses.size();
        Problem pr = new Problem();

        boolean hasFixedAnchors = false;
        for (LandmarkNode lm : landmarks.values()) if (lm.fixedAnchor) { hasFixedAnchors = true; break; }
        pr.poseZeroFree = hasFixedAnchors;

        int stride = Math.max(1, (int) Math.ceil((n - 1) / (double) (MAX_KEYFRAMES - 1)));
        List<Integer> kfList = new ArrayList<>();
        for (int i = 0; i < n; i += stride) kfList.add(i);
        if (kfList.get(kfList.size() - 1) != n - 1) kfList.add(n - 1);
        int K = kfList.size();
        pr.kf = new int[K];
        for (int j = 0; j < K; j++) pr.kf[j] = kfList.get(j);

        // Pose-in-anchor transforms and anchor lookup
        pr.anchorOf = new int[n];
        pr.relX = new double[n];
        pr.relY = new double[n];
        pr.relTh = new double[n];
        int j = 0;
        Compose acc = new Compose(0, 0, 0);
        for (int i = 0; i < n; i++) {
            if (j < K && pr.kf[j] == i) {
                acc = new Compose(0, 0, 0);
                pr.anchorOf[i] = j;
                j++;
            } else {
                OdomEdge e = odomEdges.get(i - 1);
                acc.append(e.localDx, e.localDy, e.dYaw);
                pr.anchorOf[i] = j - 1;
            }
            pr.relX[i] = acc.x; pr.relY[i] = acc.y; pr.relTh[i] = acc.th;
        }

        // State layout
        pr.poseVar = new int[K];
        int dim = 0;
        for (int k = 0; k < K; k++) {
            if (k == 0 && !hasFixedAnchors) pr.poseVar[k] = -1;   // gauge fix
            else { pr.poseVar[k] = dim; dim += 3; }
        }
        // Free landmarks that actually have factors
        java.util.HashSet<Integer> observed = new java.util.HashSet<>();
        for (MarkerFactor f : markerFactors) observed.add(f.markerId);
        for (LandmarkNode lm : landmarks.values()) {
            if (!lm.fixedAnchor && observed.contains(lm.markerId)) { pr.lmVar.put(lm.markerId, dim); dim += 2; }
        }
        pr.dim = dim;

        // Keyframe-to-keyframe odometry (composition of the recorded increments)
        pr.odDx = new double[K - 1]; pr.odDy = new double[K - 1]; pr.odDth = new double[K - 1];
        pr.odSigT = new double[K - 1]; pr.odSigTh = new double[K - 1];
        for (int k = 0; k < K - 1; k++) {
            Compose c = new Compose(0, 0, 0);
            double len = 0.0, turn = 0.0;
            for (int e = pr.kf[k]; e < pr.kf[k + 1]; e++) {
                OdomEdge ed = odomEdges.get(e);
                c.append(ed.localDx, ed.localDy, ed.dYaw);
                len += Math.hypot(ed.localDx, ed.localDy);
                turn += Math.abs(ed.dYaw);
            }
            pr.odDx[k] = c.x; pr.odDy[k] = c.y; pr.odDth[k] = normalizeAngle(c.th);
            pr.odSigT[k] = ODOM_SIGMA_T_BASE + ODOM_SIGMA_T_PER_M * len;
            pr.odSigTh[k] = ODOM_SIGMA_YAW_BASE + ODOM_SIGMA_YAW_PER_SQRT_M * Math.sqrt(len) + ODOM_SIGMA_YAW_PER_RAD * turn;
        }

        // Marker factors re-expressed in their keyframe's frame
        int m = markerFactors.size();
        pr.mfCount = m;
        pr.mfKf = new int[m]; pr.mfMarker = new int[m];
        pr.mfZx = new double[m]; pr.mfZy = new double[m]; pr.mfSig = new double[m];
        for (int f = 0; f < m; f++) {
            MarkerFactor mf = markerFactors.get(f);
            int pi = mf.poseIdx;
            double c = Math.cos(pr.relTh[pi]), s = Math.sin(pr.relTh[pi]);
            pr.mfKf[f] = pr.anchorOf[pi];
            pr.mfMarker[f] = mf.markerId;
            pr.mfZx[f] = pr.relX[pi] + c * mf.relX - s * mf.relY;
            pr.mfZy[f] = pr.relY[pi] + s * mf.relX + c * mf.relY;
            double range = Math.hypot(mf.relX, mf.relY);
            pr.mfSig[f] = (MARKER_SIGMA_BASE + MARKER_SIGMA_PER_M * range) * Math.max(1.0, mf.reprojErrorPx / 2.0);
        }

        if (pr.poseZeroFree) {
            PoseNode p0 = poses.get(0);
            pr.p0x = p0.optX; pr.p0y = p0.optY; pr.p0th = p0.optYaw;
        }
        return pr;
    }

    private double kx(Problem pr, int k) { return poses.get(pr.kf[k]).optX; }
    private double ky(Problem pr, int k) { return poses.get(pr.kf[k]).optY; }
    private double kth(Problem pr, int k) { return poses.get(pr.kf[k]).optYaw; }

    /** Evaluates the robust cost; when H != null also accumulates the normal equations (H, g = -J^T r). */
    private double linearize(Problem pr, double[][] H, double[] g) {
        double cost = 0.0;
        int K = pr.kf.length;
        double[] r = new double[3];
        double[][] Ja = new double[3][3], Jb = new double[3][3];

        // ---- odometry factors ----
        for (int k = 0; k < K - 1; k++) {
            double xa = kx(pr, k), ya = ky(pr, k), ta = kth(pr, k);
            double xb = kx(pr, k + 1), yb = ky(pr, k + 1), tb = kth(pr, k + 1);
            double c = Math.cos(ta), s = Math.sin(ta);
            double dx = xb - xa, dy = yb - ya;
            double rx = c * dx + s * dy - pr.odDx[k];
            double ry = -s * dx + c * dy - pr.odDy[k];
            double rt = normalizeAngle(tb - ta - pr.odDth[k]);
            double wt = 1.0 / pr.odSigT[k], wr = 1.0 / pr.odSigTh[k];
            r[0] = rx * wt; r[1] = ry * wt; r[2] = rt * wr;
            cost += 0.5 * (r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
            if (H == null) continue;
            // d r / d (xa,ya,ta)
            fill(Ja, -c * wt, -s * wt, (-s * dx + c * dy) * wt,
                      s * wt, -c * wt, (-c * dx - s * dy) * wt,
                      0, 0, -wr);
            // d r / d (xb,yb,tb)
            fill(Jb, c * wt, s * wt, 0,
                     -s * wt, c * wt, 0,
                     0, 0, wr);
            accumulate(H, g, r, 3, pr.poseVar[k], 3, Ja, pr.poseVar[k + 1], 3, Jb);
        }

        // ---- marker factors (Huber) ----
        double[] rm = new double[2];
        double[][] Jp = new double[2][3], Jl = new double[2][2];
        for (int f = 0; f < pr.mfCount; f++) {
            LandmarkNode lm = landmarks.get(pr.mfMarker[f]);
            if (lm == null) continue;
            int k = pr.mfKf[f];
            double xa = kx(pr, k), ya = ky(pr, k), ta = kth(pr, k);
            double c = Math.cos(ta), s = Math.sin(ta);
            double dx = lm.x - xa, dy = lm.y - ya;
            double inv = 1.0 / pr.mfSig[f];
            double ex = (c * dx + s * dy - pr.mfZx[f]) * inv;
            double ey = (-s * dx + c * dy - pr.mfZy[f]) * inv;
            double nrm = Math.hypot(ex, ey);
            double w = nrm <= HUBER_DELTA ? 1.0 : HUBER_DELTA / nrm;
            cost += nrm <= HUBER_DELTA ? 0.5 * nrm * nrm : HUBER_DELTA * (nrm - 0.5 * HUBER_DELTA);
            if (H == null) continue;
            double sw = Math.sqrt(w);
            rm[0] = ex * sw; rm[1] = ey * sw;
            Jp[0][0] = -c * inv * sw; Jp[0][1] = -s * inv * sw; Jp[0][2] = (-s * dx + c * dy) * inv * sw;
            Jp[1][0] = s * inv * sw;  Jp[1][1] = -c * inv * sw; Jp[1][2] = (-c * dx - s * dy) * inv * sw;
            Jl[0][0] = c * inv * sw;  Jl[0][1] = s * inv * sw;
            Jl[1][0] = -s * inv * sw; Jl[1][1] = c * inv * sw;
            Integer lv = pr.lmVar.get(pr.mfMarker[f]);
            accumulate(H, g, rm, 2, pr.poseVar[k], 3, Jp, lv == null ? -1 : lv, 2, Jl);
        }

        // ---- weak prior on pose 0 when it is free (relocalization mode) ----
        if (pr.poseZeroFree && pr.poseVar[0] >= 0) {
            double sx = 5.0, sth = 0.5;
            double ex = (kx(pr, 0) - pr.p0x) / sx, ey = (ky(pr, 0) - pr.p0y) / sx;
            double et = normalizeAngle(kth(pr, 0) - pr.p0th) / sth;
            cost += 0.5 * (ex * ex + ey * ey + et * et);
            if (H != null) {
                int v = pr.poseVar[0];
                H[v][v] += 1.0 / (sx * sx); H[v + 1][v + 1] += 1.0 / (sx * sx); H[v + 2][v + 2] += 1.0 / (sth * sth);
                g[v] -= ex / sx; g[v + 1] -= ey / sx; g[v + 2] -= et / sth;
            }
        }
        return cost;
    }

    private static void fill(double[][] J, double... v) {
        int idx = 0;
        for (int i = 0; i < J.length; i++) for (int j = 0; j < J[i].length; j++) J[i][j] = v[idx++];
    }

    /** H += Ja'Ja etc. for a residual with m rows and two variable blocks (start index <0 means fixed). */
    private static void accumulate(double[][] H, double[] g, double[] r, int m,
                                   int ia, int da, double[][] Ja, int ib, int db, double[][] Jb) {
        for (int p = 0; p < da; p++) {
            if (ia < 0) break;
            double gp = 0.0;
            for (int k = 0; k < m; k++) gp += Ja[k][p] * r[k];
            g[ia + p] -= gp;
            for (int q = 0; q < da; q++) {
                double h = 0.0;
                for (int k = 0; k < m; k++) h += Ja[k][p] * Ja[k][q];
                H[ia + p][ia + q] += h;
            }
        }
        for (int p = 0; p < db; p++) {
            if (ib < 0) break;
            double gp = 0.0;
            for (int k = 0; k < m; k++) gp += Jb[k][p] * r[k];
            g[ib + p] -= gp;
            for (int q = 0; q < db; q++) {
                double h = 0.0;
                for (int k = 0; k < m; k++) h += Jb[k][p] * Jb[k][q];
                H[ib + p][ib + q] += h;
            }
        }
        if (ia >= 0 && ib >= 0) {
            for (int p = 0; p < da; p++) for (int q = 0; q < db; q++) {
                double h = 0.0;
                for (int k = 0; k < m; k++) h += Ja[k][p] * Jb[k][q];
                H[ia + p][ib + q] += h;
                H[ib + q][ia + p] += h;
            }
        }
    }

    /** Solves A x = b for symmetric positive definite A (in place Cholesky). Returns null if not PD. */
    private static double[] choleskySolve(double[][] A, double[] b) {
        int n = b.length;
        double[][] L = new double[n][n];
        for (int i = 0; i < n; i++) {
            for (int j = 0; j <= i; j++) {
                double sum = A[i][j];
                for (int k = 0; k < j; k++) sum -= L[i][k] * L[j][k];
                if (i == j) {
                    if (sum <= 1e-14) return null;
                    L[i][i] = Math.sqrt(sum);
                } else {
                    L[i][j] = sum / L[j][j];
                }
            }
        }
        double[] y = new double[n];
        for (int i = 0; i < n; i++) {
            double sum = b[i];
            for (int k = 0; k < i; k++) sum -= L[i][k] * y[k];
            y[i] = sum / L[i][i];
        }
        double[] x = new double[n];
        for (int i = n - 1; i >= 0; i--) {
            double sum = y[i];
            for (int k = i + 1; k < n; k++) sum -= L[k][i] * x[k];
            x[i] = sum / L[i][i];
        }
        return x;
    }

    private void applyStep(Problem pr, double[] delta, double sign) {
        for (int k = 0; k < pr.kf.length; k++) {
            int v = pr.poseVar[k];
            if (v < 0) continue;
            PoseNode p = poses.get(pr.kf[k]);
            p.optX += sign * delta[v];
            p.optY += sign * delta[v + 1];
            p.optYaw = normalizeAngle(p.optYaw + sign * delta[v + 2]);
        }
        for (Map.Entry<Integer, Integer> e : pr.lmVar.entrySet()) {
            LandmarkNode lm = landmarks.get(e.getKey());
            lm.x += sign * delta[e.getValue()];
            lm.y += sign * delta[e.getValue() + 1];
        }
    }

    /** Runs LM over the sub-sampled graph, then re-generates non-keyframe poses. */
    private void optimizeGraph() {
        int n = poses.size();
        if (n < 2 || markerFactors.isEmpty()) return;
        long t0 = System.nanoTime();
        Problem pr = build();
        if (pr.dim == 0) return;

        double lambda = 1e-3;
        double cost = linearize(pr, null, null);
        lastSolveCostBefore = cost;
        int iters = 0;
        for (int it = 0; it < MAX_LM_ITERATIONS; it++) {
            double[][] H = new double[pr.dim][pr.dim];
            double[] g = new double[pr.dim];
            linearize(pr, H, g);
            boolean accepted = false;
            for (int attempt = 0; attempt < 8; attempt++) {
                double[][] A = new double[pr.dim][];
                for (int i = 0; i < pr.dim; i++) {
                    A[i] = H[i].clone();
                    A[i][i] += lambda * Math.max(H[i][i], 1e-6) + 1e-9;
                }
                double[] delta = choleskySolve(A, g);
                if (delta == null) { lambda *= 10.0; continue; }
                applyStep(pr, delta, +1.0);
                double newCost = linearize(pr, null, null);
                if (newCost < cost) {
                    double maxStep = 0.0;
                    for (double d : delta) maxStep = Math.max(maxStep, Math.abs(d));
                    cost = newCost;
                    lambda = Math.max(lambda * 0.3, 1e-7);
                    accepted = true;
                    iters++;
                    if (maxStep < 1e-5) it = MAX_LM_ITERATIONS;   // converged
                    break;
                }
                applyStep(pr, delta, -1.0);   // revert and increase damping
                lambda *= 10.0;
            }
            if (!accepted) break;
        }
        lastSolveIterations = iters;
        lastSolveCostAfter = cost;

        regeneratePoses(pr);
        lastSolveMicros = (System.nanoTime() - t0) / 1000L;
    }

    /** Re-creates non-keyframe poses by chaining recorded odometry between solved keyframes. */
    private void regeneratePoses(Problem pr) {
        int K = pr.kf.length;
        for (int k = 0; k < K - 1; k++) {
            int a = pr.kf[k], b = pr.kf[k + 1];
            if (b - a <= 1) continue;
            PoseNode pa = poses.get(a), pb = poses.get(b);
            // chain from a to b
            double x = pa.optX, y = pa.optY, th = pa.optYaw;
            double[] cx = new double[b - a + 1], cy = new double[b - a + 1], ct = new double[b - a + 1];
            cx[0] = x; cy[0] = y; ct[0] = th;
            for (int i = a; i < b; i++) {
                OdomEdge e = odomEdges.get(i);
                double c = Math.cos(th), s = Math.sin(th);
                x += c * e.localDx - s * e.localDy;
                y += s * e.localDx + c * e.localDy;
                th += e.dYaw;
                cx[i - a + 1] = x; cy[i - a + 1] = y; ct[i - a + 1] = th;
            }
            double ddx = pb.optX - x, ddy = pb.optY - y;
            double ddt = normalizeAngle(pb.optYaw - th);
            for (int i = a + 1; i < b; i++) {
                double f = (i - a) / (double) (b - a);
                PoseNode p = poses.get(i);
                p.optX = cx[i - a] + f * ddx;
                p.optY = cy[i - a] + f * ddy;
                p.optYaw = normalizeAngle(ct[i - a] + f * ddt);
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
