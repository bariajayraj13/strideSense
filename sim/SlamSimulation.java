package com.stridesense.app;

import java.io.*;
import java.util.*;

/**
 * Desktop validation of SlamGraphOptimizer (the same file that ships in the Android app).
 *
 * A simulated person walks a known path. A simulated VIO (ARCore stand-in) integrates noisy odometry
 * with heading drift and scale error; simulated ArUco detections are generated from the TRUE pose
 * with range-dependent noise. The optimizer is driven exactly the way MainActivity drives it
 * (addPose + addMarkerObservation, 10 Hz). Ground truth is therefore known, so errors are exact.
 *
 * THIS DATA IS SYNTHETIC. It validates the algorithm; it is not a substitute for real room experiments.
 *
 * Pose convention (matches MainActivity): frame rotated by theta, forward direction = (-sin(theta), cos(theta)),
 * marker measurement z = R(-theta) (m - p).
 */
public final class SlamSimulation {

    // ------------------------------------------------------------------ config
    static final class Cfg {
        String name;
        double[][] path;               // waypoints in map frame (metres)
        double[][] markers;            // [id][x,y] in map frame
        int[] markerIds;
        double speed = 0.9, turnRate = 1.2, dt = 0.1;
        double scaleMean = 0.012, scaleStd = 0.008;   // VIO scale error
        double yawBiasStd = 0.0025;                   // rad/s, random sign per run
        double yawWalkStd = 0.01;                     // rad/sqrt(s)
        double stepNoise = 0.003;                     // m per 0.1 s step
        double obsSigmaBase = 0.02, obsSigmaPerM = 0.015;
        double outlierProb = 0.01, dropoutProb = 0.0;
        double maxRange = 4.0, minRange = 0.4, halfFov = 0.75;
        // repeat-run
        double[] startOffset = null;   // {x, y, theta} of true start pose in saved-map frame
        List<SessionData.MarkerPoint> priorMap = null;
        boolean withImu = false;
        double imuOffsetS = 0.0;
    }

    static final class Truth { double t, x, y, th; }

    static final class Result {
        String name;
        double[] tt;
        double[] gx, gy, gth, rawX, rawY, optX, optY, optYaw;
        double rawAte, slamAte, rawFinal, slamFinal, rawMax, slamMax, pathLen;
        double markerErrMean = Double.NaN, markerErrMax = Double.NaN;
        int lcCount, framesWithMarkers, frames, markersMapped;
        double lcBefore, lcAfter, maxNoMarkerS, maxSolveMs;
        boolean relocalized; long relocMs; double relocErr;
        Map<Integer, double[]> estMarkers = new TreeMap<>();
        List<double[]> obsLog = new ArrayList<>();   // t, id, camX, camY, range
        List<double[]> imu = new ArrayList<>();      // t, type(0 acc,1 gyro), x,y,z
        SlamGraphOptimizer slam;
    }

    // ------------------------------------------------------------------ geometry
    static double wrap(double a) { while (a > Math.PI) a -= 2 * Math.PI; while (a < -Math.PI) a += 2 * Math.PI; return a; }

    static List<Truth> truthTrack(Cfg c) {
        List<Truth> out = new ArrayList<>();
        double x = c.path[0][0], y = c.path[0][1], t = 0;
        double phi = Math.atan2(c.path[1][1] - y, c.path[1][0] - x);
        Truth s0 = new Truth(); s0.t = 0; s0.x = x; s0.y = y; s0.th = phi - Math.PI / 2; out.add(s0);
        for (int i = 0; i + 1 < c.path.length; i++) {
            double ax = c.path[i][0], ay = c.path[i][1], bx = c.path[i + 1][0], by = c.path[i + 1][1];
            double segPhi = Math.atan2(by - ay, bx - ax);
            double dphi = wrap(segPhi - phi);
            if (Math.abs(dphi) > 1e-6) {
                int steps = Math.max(1, (int) Math.ceil(Math.abs(dphi) / (c.turnRate * c.dt)));
                for (int k = 1; k <= steps; k++) {
                    t += c.dt; phi += dphi / steps;
                    Truth s = new Truth(); s.t = t; s.x = x; s.y = y; s.th = phi - Math.PI / 2; out.add(s);
                }
                phi = segPhi;
            }
            double len = Math.hypot(bx - ax, by - ay);
            int steps = Math.max(1, (int) Math.round(len / (c.speed * c.dt)));
            for (int k = 1; k <= steps; k++) {
                t += c.dt;
                Truth s = new Truth(); s.t = t; s.x = ax + (bx - ax) * k / steps; s.y = ay + (by - ay) * k / steps;
                s.th = phi - Math.PI / 2; out.add(s);
            }
            x = bx; y = by;
        }
        return out;
    }

    // ------------------------------------------------------------------ one simulated run
    static Result run(Cfg c, long seed, boolean applyCorrection) {
        Random rnd = new Random(seed);
        List<Truth> tr = truthTrack(c);
        int n = tr.size();
        Result R = new Result();
        R.name = c.name;
        R.tt = new double[n]; R.gx = new double[n]; R.gy = new double[n]; R.gth = new double[n];
        R.rawX = new double[n]; R.rawY = new double[n]; R.optX = new double[n]; R.optY = new double[n]; R.optYaw = new double[n];

        // Map-frame truth (apply start offset for repeat runs)
        double ox = 0, oy = 0, oth = 0;
        if (c.startOffset != null) { ox = c.startOffset[0]; oy = c.startOffset[1]; oth = c.startOffset[2]; }
        double t0x = tr.get(0).x, t0y = tr.get(0).y, t0th = tr.get(0).th;
        for (int i = 0; i < n; i++) {
            Truth s = tr.get(i);
            double dx = s.x - t0x, dy = s.y - t0y;
            // express in start frame, then place start frame at offset pose
            double cs = Math.cos(-t0th), sn = Math.sin(-t0th);
            double lx = dx * cs - dy * sn, ly = dx * sn + dy * cs;
            double co = Math.cos(oth), so = Math.sin(oth);
            R.gx[i] = t0x + ox + lx * co - ly * so;
            R.gy[i] = t0y + oy + lx * so + ly * co;
            R.gth[i] = wrap(s.th - t0th + t0th + oth);
            R.tt[i] = s.t;
        }

        double scale = 1.0 + c.scaleMean + c.scaleStd * rnd.nextGaussian();
        double bias = c.yawBiasStd * rnd.nextGaussian();
        SlamGraphOptimizer slam = new SlamGraphOptimizer();
        if (c.priorMap != null) slam.loadPriorMarkerMap(c.priorMap);
        R.slam = slam;

        // raw VIO state in its own frame, starting at origin with yaw 0
        double rx = 0, ry = 0, rth = 0;
        int noMarkerRun = 0, maxNoMarker = 0;
        long maxSolveUs = 0;
        for (int i = 0; i < n; i++) {
            if (i > 0) {
                Truth a = tr.get(i - 1), b = tr.get(i);
                double dx = b.x - a.x, dy = b.y - a.y;
                double cs = Math.cos(-a.th), sn = Math.sin(-a.th);
                double lx = dx * cs - dy * sn, ly = dx * sn + dy * cs;
                double dth = wrap(b.th - a.th);
                lx = scale * lx + c.stepNoise * rnd.nextGaussian();
                ly = scale * ly + c.stepNoise * rnd.nextGaussian();
                dth += bias * c.dt + c.yawWalkStd * Math.sqrt(c.dt) * rnd.nextGaussian();
                double cr = Math.cos(rth), sr = Math.sin(rth);
                rx += cr * lx - sr * ly; ry += sr * lx + cr * ly; rth = wrap(rth + dth);
            }
            R.rawX[i] = rx; R.rawY[i] = ry;
            long ms = Math.round(R.tt[i] * 1000.0);
            slam.addPose(ms, ms * 1_000_000L, rx, ry, 0.0, rth, 0, applyCorrection ? "VIO_ARUCO" : "VIO_BASE");

            // detections generated from TRUE pose in map frame
            boolean seen = false;
            for (int m = 0; m < c.markerIds.length; m++) {
                double mx = c.markers[m][0], my = c.markers[m][1];
                double dx = mx - R.gx[i], dy = my - R.gy[i];
                double cs = Math.cos(-R.gth[i]), sn = Math.sin(-R.gth[i]);
                double zx = dx * cs - dy * sn, zy = dx * sn + dy * cs;
                double range = Math.hypot(zx, zy);
                if (zy < 0.3 || range > c.maxRange || range < c.minRange) continue;
                if (Math.abs(Math.atan2(zx, zy)) > c.halfFov) continue;
                if (rnd.nextDouble() < c.dropoutProb) continue;
                double sg = c.obsSigmaBase + c.obsSigmaPerM * range;
                double mzx = zx + sg * rnd.nextGaussian(), mzy = zy + sg * rnd.nextGaussian();
                if (rnd.nextDouble() < c.outlierProb) { mzx += (rnd.nextBoolean() ? 1 : -1) * 0.8; mzy += 0.8; }
                double reproj = 0.8 + 0.4 * rnd.nextDouble();
                slam.addMarkerObservation(c.markerIds[m], mzx, mzy, 1.4, 0.0, reproj, ms, applyCorrection);
                R.obsLog.add(new double[]{R.tt[i], c.markerIds[m], mzx, mzy, range});
                seen = true;
            }
            maxSolveUs = Math.max(maxSolveUs, slam.getLastSolveMicros());
            R.frames++;
            if (seen) { R.framesWithMarkers++; noMarkerRun = 0; } else { noMarkerRun++; maxNoMarker = Math.max(maxNoMarker, noMarkerRun); }
        }
        List<SlamGraphOptimizer.PoseNode> P = slam.getPoses();
        for (int i = 0; i < n; i++) { R.optX[i] = P.get(i).optX; R.optY[i] = P.get(i).optY; R.optYaw[i] = P.get(i).optYaw; }

        // For the repeat-run baseline the raw VIO is in its own start frame; place it on the truth start pose (the best a
        // map-less system could do is assume start == map origin), i.e. NO registration: raw frame == map frame.
        double se = 0, sr2 = 0, rawMax = 0, slamMax = 0;
        for (int i = 0; i < n; i++) {
            double er = Math.hypot(R.rawX[i] - R.gx[i], R.rawY[i] - R.gy[i]);
            double es = Math.hypot(R.optX[i] - R.gx[i], R.optY[i] - R.gy[i]);
            sr2 += er * er; se += es * es; rawMax = Math.max(rawMax, er); slamMax = Math.max(slamMax, es);
        }
        R.rawAte = Math.sqrt(sr2 / n); R.slamAte = Math.sqrt(se / n);
        R.rawMax = rawMax; R.slamMax = slamMax;
        R.rawFinal = Math.hypot(R.rawX[n - 1] - R.gx[n - 1], R.rawY[n - 1] - R.gy[n - 1]);
        R.slamFinal = Math.hypot(R.optX[n - 1] - R.gx[n - 1], R.optY[n - 1] - R.gy[n - 1]);
        for (int i = 1; i < n; i++) R.pathLen += Math.hypot(R.gx[i] - R.gx[i - 1], R.gy[i] - R.gy[i - 1]);
        // markers
        double me = 0, mm = 0; int cnt = 0;
        for (SlamGraphOptimizer.LandmarkNode lm : slam.getLandmarks()) {
            R.estMarkers.put(lm.markerId, new double[]{lm.x, lm.y});
            for (int m = 0; m < c.markerIds.length; m++) if (c.markerIds[m] == lm.markerId) {
                double e = Math.hypot(lm.x - c.markers[m][0], lm.y - c.markers[m][1]);
                me += e; mm = Math.max(mm, e); cnt++;
            }
        }
        R.markersMapped = cnt;
        if (cnt > 0) { R.markerErrMean = me / cnt; R.markerErrMax = mm; }
        R.lcCount = slam.getLoopClosureCount(); R.lcBefore = slam.getLastResidualBeforeM(); R.lcAfter = slam.getLastResidualAfterM();
        R.maxNoMarkerS = maxNoMarker * c.dt; R.maxSolveMs = maxSolveUs / 1000.0;
        R.relocalized = slam.isRelocalized(); R.relocMs = slam.getRelocalizationTimeMs(); R.relocErr = slam.getRelocalizationErrorM();

        if (c.withImu) synthImu(R, tr, c, rnd, scale, bias);
        return R;
    }

    /** Upright phone: gravity on device +Y, rotation about world vertical = rotation about device Y. Camera/IMU clock offset applied. */
    static void synthImu(Result R, List<Truth> tr, Cfg c, Random rnd, double scale, double bias) {
        double end = tr.get(tr.size() - 1).t;
        for (double t = 0; t <= end; t += 0.01) {
            int k = Math.min(tr.size() - 2, Math.max(0, (int) (t / c.dt)));
            double rate = wrap(tr.get(k + 1).th - tr.get(k).th) / c.dt + bias;     // rad/s about vertical
            double ts = t + c.imuOffsetS;  // IMU stamps are shifted relative to camera clock
            R.imu.add(new double[]{ts, 1, 0.01 * rnd.nextGaussian(), rate + 0.01 * rnd.nextGaussian(), 0.01 * rnd.nextGaussian()});
            R.imu.add(new double[]{ts, 0, 0.05 * rnd.nextGaussian(), 9.81 + 0.05 * rnd.nextGaussian(), 0.05 * rnd.nextGaussian()});
        }
    }

    // ------------------------------------------------------------------ experiments
    static Cfg rectLoop(String name) {
        Cfg c = new Cfg(); c.name = name;
        c.path = new double[][]{{0, 0}, {0, 4}, {3, 4}, {3, 0}, {0, 0}, {0, 1.6}, {0, 0}};   // ends where it started
        c.markerIds = new int[]{0, 1, 2, 3, 4, 5, 6, 7};
        c.markers = new double[][]{{0.2, 4.7}, {-0.3, 4.7}, {3.7, 4.3}, {3.7, 3.0}, {3.0, -0.7}, {1.8, -0.7}, {-0.7, 0.4}, {-0.7, -0.3}};
        return c;
    }

    static Cfg simplePath() {
        Cfg c = new Cfg(); c.name = "1_simple_L_path";
        c.path = new double[][]{{0, 0}, {0, 5}, {4, 5}};
        c.markerIds = new int[]{0, 1, 2, 3};
        c.markers = new double[][]{{0.3, 5.7}, {-0.5, 5.7}, {4.7, 5.3}, {4.7, 4.2}};
        return c;
    }

    static Cfg markerLoss() {
        Cfg c = rectLoop("2_marker_loss_path");
        c.markerIds = new int[]{0, 1, 6, 7};
        c.markers = new double[][]{{0.2, 4.7}, {-0.3, 4.7}, {-0.7, 0.4}, {-0.7, -0.3}};
        return c;
    }

    static Cfg difficult() {
        Cfg c = rectLoop("5_difficult_condition");
        c.markerIds = new int[]{0, 2, 4, 6};
        c.markers = new double[][]{{0.2, 4.7}, {3.7, 4.3}, {3.0, -0.7}, {-0.7, 0.4}};
        c.scaleMean = 0.03; c.scaleStd = 0.012; c.yawBiasStd = 0.005; c.yawWalkStd = 0.02; c.stepNoise = 0.006;
        c.obsSigmaBase = 0.04; c.obsSigmaPerM = 0.03; c.outlierProb = 0.04; c.dropoutProb = 0.30; c.maxRange = 3.2;
        return c;
    }

    // ------------------------------------------------------------------ stats helpers
    static double mean(double[] a) { double s = 0; for (double v : a) s += v; return s / a.length; }
    static double std(double[] a) { double m = mean(a), s = 0; for (double v : a) s += (v - m) * (v - m); return Math.sqrt(s / Math.max(1, a.length - 1)); }

    // ------------------------------------------------------------------ main
    public static void main(String[] args) throws Exception {
        String outDir = args.length > 0 ? args[0] : "sim_out";
        int trials = args.length > 1 ? Integer.parseInt(args[1]) : 30;
        new File(outDir).mkdirs();
        StringBuilder md = new StringBuilder();
        StringBuilder csv = new StringBuilder("experiment,trials,raw_ate_m_mean,raw_ate_m_std,slam_ate_m_mean,slam_ate_m_std,raw_final_m_mean,slam_final_m_mean,raw_drift_per_m,slam_drift_per_m,marker_err_m_mean,lc_count_mean,lc_resid_before_m,lc_resid_after_m,max_no_marker_s,detect_rate_pct,max_solve_ms\n");
        md.append("# Synthetic validation of SlamGraphOptimizer (SIMULATED data, not real experiments)\n\n");
        md.append("Each row averages ").append(trials).append(" random trials (different VIO drift, noise and outliers). ")
          .append("ATE = RMSE of position error against the known true path. Baseline = raw VIO (no marker corrections); SLAM = VIO + ArUco graph optimization.\n\n");
        md.append("| Experiment | Raw VIO ATE (m) | VIO+ArUco ATE (m) | Raw final err (m) | SLAM final err (m) | Raw drift/m | SLAM drift/m | Marker pos. err (m) | LC residual before→after (m) | Longest no-marker (s) | Detect rate | Max solve (ms, PC) |\n");
        md.append("|---|---|---|---|---|---|---|---|---|---|---|---|\n");

        List<Cfg> cfgs = new ArrayList<>();
        cfgs.add(simplePath());
        cfgs.add(markerLoss());
        Cfg loop = rectLoop("3_closed_loop"); loop.withImu = true; loop.imuOffsetS = 0.04; cfgs.add(loop);
        cfgs.add(difficult());
        Cfg laps = rectLoop("6_three_laps_long_run");
        laps.path = new double[][]{{0, 0}, {0, 4}, {3, 4}, {3, 0}, {0, 0}, {0, 4}, {3, 4}, {3, 0}, {0, 0}, {0, 4}, {3, 4}, {3, 0}, {0, 0}, {0, 1.6}, {0, 0}};
        cfgs.add(laps);

        Map<String, Result> saved = new LinkedHashMap<>();
        for (Cfg c : cfgs) {
            double[] rawAte = new double[trials], slAte = new double[trials], rawF = new double[trials], slF = new double[trials];
            double[] mk = new double[trials], lc = new double[trials], lcb = new double[trials], lca = new double[trials];
            double[] nom = new double[trials], det = new double[trials], solve = new double[trials], plen = new double[trials];
            for (int s = 0; s < trials; s++) {
                Result base = run(c, 1000 + s, false);
                Result sl = run(c, 1000 + s, true);   // identical seed -> identical drift, noise, detections
                rawAte[s] = base.rawAte; slAte[s] = sl.slamAte; rawF[s] = base.rawFinal; slF[s] = sl.slamFinal;
                mk[s] = Double.isNaN(sl.markerErrMean) ? 0 : sl.markerErrMean; lc[s] = sl.lcCount; lcb[s] = sl.lcBefore; lca[s] = sl.lcAfter;
                nom[s] = sl.maxNoMarkerS; det[s] = 100.0 * sl.framesWithMarkers / sl.frames; solve[s] = sl.maxSolveMs; plen[s] = sl.pathLen;
                if (s == 0) { saved.put(c.name, sl); saved.put(c.name + "__base", base); }
            }
            double pl = mean(plen);
            md.append(String.format(Locale.US, "| %s | %.3f ± %.3f | %.3f ± %.3f | %.3f | %.3f | %.4f | %.4f | %.3f | %.3f → %.3f | %.1f | %.0f%% | %.1f |\n",
                    c.name, mean(rawAte), std(rawAte), mean(slAte), std(slAte), mean(rawF), mean(slF), mean(rawF) / pl, mean(slF) / pl,
                    mean(mk), mean(lcb), mean(lca), mean(nom), mean(det), mean(solve)));
            csv.append(String.format(Locale.US, "%s,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.5f,%.5f,%.4f,%.2f,%.4f,%.4f,%.1f,%.1f,%.2f\n",
                    c.name, trials, mean(rawAte), std(rawAte), mean(slAte), std(slAte), mean(rawF), mean(slF), mean(rawF) / pl, mean(slF) / pl,
                    mean(mk), mean(lc), mean(lcb), mean(lca), mean(nom), mean(det), mean(solve)));
        }

        // ---- Experiment 4: repeat run / relocalization ----
        {
            double[] rawAte = new double[trials], slAte = new double[trials], rawF = new double[trials], slF = new double[trials];
            double[] rt = new double[trials], re = new double[trials], mk = new double[trials], solve = new double[trials], plen = new double[trials], rel = new double[trials];
            double[] anchErr = new double[trials];
            for (int s = 0; s < trials; s++) {
                Cfg c1 = rectLoop("4_run1_mapping");
                Result r1 = run(c1, 5000 + s, true);
                List<SessionData.MarkerPoint> prior = new ArrayList<>();
                double ae = 0; int na = 0;
                for (Map.Entry<Integer, double[]> e : r1.estMarkers.entrySet()) {
                    prior.add(new SessionData.MarkerPoint(e.getKey(), "AR-" + e.getKey(), e.getValue()[0], e.getValue()[1], 1.4, 0, true, 0));
                    for (int m = 0; m < c1.markerIds.length; m++) if (c1.markerIds[m] == e.getKey()) { ae += Math.hypot(e.getValue()[0] - c1.markers[m][0], e.getValue()[1] - c1.markers[m][1]); na++; }
                }
                anchErr[s] = ae / Math.max(1, na);
                Cfg c2 = rectLoop("4_repeat_run_relocalization");
                c2.startOffset = new double[]{0.25, -0.15, 0.09};   // new session starts ~0.3 m and 5 deg away from run-1 start
                c2.priorMap = prior;
                Result base = run(c2, 7000 + s, false);
                Result sl = run(c2, 7000 + s, true);
                rawAte[s] = base.rawAte; slAte[s] = sl.slamAte; rawF[s] = base.rawFinal; slF[s] = sl.slamFinal;
                rt[s] = sl.relocalized ? sl.relocMs / 1000.0 : Double.NaN; re[s] = sl.relocErr; mk[s] = sl.markerErrMean; solve[s] = sl.maxSolveMs; plen[s] = sl.pathLen;
                if (s == 0) { saved.put("4_repeat_run_relocalization", sl); saved.put("4_repeat_run_relocalization__base", base); saved.put("4_run1_mapping", r1); }
            }
            double okRate = 0; double rtm = 0; int k = 0; for (double v : rt) if (!Double.isNaN(v)) { rtm += v; k++; }
            okRate = 100.0 * k / trials; rtm = k > 0 ? rtm / k : Double.NaN;
            double pl = mean(plen);
            md.append(String.format(Locale.US, "| 4_repeat_run_relocalization | %.3f ± %.3f | %.3f ± %.3f | %.3f | %.3f | %.4f | %.4f | %.3f (saved-map anchors: %.3f) | n/a | n/a | n/a | %.1f |\n",
                    mean(rawAte), std(rawAte), mean(slAte), std(slAte), mean(rawF), mean(slF), mean(rawF) / pl, mean(slF) / pl, mean(mk), mean(anchErr), mean(solve)));
            csv.append(String.format(Locale.US, "4_repeat_run_relocalization,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.5f,%.5f,%.4f,,,,,,%.2f\n",
                    trials, mean(rawAte), std(rawAte), mean(slAte), std(slAte), mean(rawF), mean(slF), mean(rawF) / pl, mean(slF) / pl, mean(mk), mean(solve)));
            md.append("\nRepeat run: relocalized in ").append(String.format(Locale.US, "%.0f%%", okRate))
              .append(" of trials, mean time to relocalize ").append(String.format(Locale.US, "%.1f s", rtm))
              .append(", mean initial offset corrected ").append(String.format(Locale.US, "%.3f m", mean(re)))
              .append(". The raw-VIO baseline here has NO map registration, so its error includes the start-pose offset between sessions (0.25 m, -0.15 m, 5 deg).\n");
        }

        md.append("\n## Notes\n- Simulated detections use range-dependent Gaussian noise plus outliers/dropouts (see `Cfg` in SlamSimulation.java).\n")
          .append("- Max solve time is measured on a PC JVM; a phone is typically several times slower.\n")
          .append("- Closed-loop ATE gains come mainly from re-observing early markers at the end of the path.\n");
        write(outDir + "/synthetic_validation.md", md.toString());
        write(outDir + "/synthetic_validation.csv", csv.toString());

        // ---- representative runs in app export schema ----
        for (Map.Entry<String, Result> e : saved.entrySet()) {
            if (e.getKey().endsWith("__base")) continue;
            Result r = e.getValue();
            Cfg c = null;
            for (Cfg cc : cfgs) if (cc.name.equals(e.getKey())) c = cc;
            if (c == null) c = e.getKey().startsWith("4_") ? rectLoop(e.getKey()) : null;
            write(outDir + "/SYNTHETIC_" + e.getKey() + ".json", toJson(r, c, e.getKey()));
            write(outDir + "/SYNTHETIC_" + e.getKey() + "_gt.json", gtJson(r, c));
        }
        System.out.println(md);
    }

    static void write(String path, String s) throws IOException { try (Writer w = new FileWriter(path)) { w.write(s); } }

    static String f(double v) { return String.format(Locale.US, "%.5f", v); }

    static String gtJson(Result r, Cfg c) {
        StringBuilder sb = new StringBuilder("{\n  \"description\": \"SYNTHETIC ground truth for ").append(r.name).append("\",\n  \"path_waypoints_m\": [");
        int n = r.gx.length; int step = Math.max(1, n / 200);
        for (int i = 0; i < n; i += step) sb.append(i > 0 ? "," : "").append("[").append(f(r.gx[i])).append(",").append(f(r.gy[i])).append("]");
        sb.append("],\n  \"markers_m\": {");
        Cfg cc = c != null ? c : rectLoop("x");
        for (int m = 0; m < cc.markerIds.length; m++)
            sb.append(m > 0 ? "," : "").append("\"").append(cc.markerIds[m]).append("\": {\"x\": ").append(f(cc.markers[m][0])).append(", \"y\": ").append(f(cc.markers[m][1])).append("}");
        return sb.append("}\n}\n").toString();
    }

    static String toJson(Result r, Cfg c, String key) {
        int n = r.tt.length;
        StringBuilder sb = new StringBuilder();
        sb.append("{\n\"format\": \"StrideSense IE415 Visual-Inertial ArUco SLAM\",\n\"formatVersion\": 3,\n");
        sb.append("\"synthetic\": true,\n\"syntheticNote\": \"SIMULATED data from sim/SlamSimulation.java - NOT a real room experiment\",\n");
        sb.append("\"id\": \"").append(key).append("\",\n\"durationMs\": ").append(Math.round(r.tt[n - 1] * 1000)).append(",\n");
        boolean reloc = r.slam.isRelocalizationMode();
        sb.append("\"trackingMode\": \"ARCORE_VIO_ARUCO_SLAM\",\n\"arucoCorrectionEnabled\": true,\n");
        sb.append("\"relocalizationMode\": ").append(reloc).append(",\n\"relocalized\": ").append(r.relocalized).append(",\n");
        sb.append("\"relocalizationTimeMs\": ").append(r.relocMs).append(",\n\"relocalizationErrorM\": ").append(f(r.relocErr)).append(",\n");
        sb.append("\"loopClosureCount\": ").append(r.lcCount).append(",\n\"lastResidualBeforeM\": ").append(f(r.lcBefore)).append(",\n\"lastResidualAfterM\": ").append(f(r.lcAfter)).append(",\n");
        sb.append("\"framesProcessed\": ").append(r.frames).append(",\n\"framesWithMarkers\": ").append(r.framesWithMarkers).append(",\n");
        sb.append("\"markerDetectionRatePct\": ").append(f(100.0 * r.framesWithMarkers / r.frames)).append(",\n\"avgFps\": 10.0,\n");
        sb.append("\"points\": [\n");
        for (int i = 0; i < n; i++) {
            long ms = Math.round(r.tt[i] * 1000);
            sb.append("{\"elapsedMs\":").append(ms).append(",\"timestampNs\":").append(ms * 1_000_000L)
              .append(",\"xMeters\":").append(f(r.optX[i])).append(",\"yMeters\":").append(f(r.optY[i])).append(",\"zMeters\":0,\"yawRad\":").append(f(r.optYaw[i]))
              .append(",\"rawXMeters\":").append(f(r.rawX[i])).append(",\"rawYMeters\":").append(f(r.rawY[i])).append(",\"steps\":0,\"source\":\"VIO_ARUCO\"}").append(i + 1 < n ? ",\n" : "\n");
        }
        sb.append("],\n\"markers\": [\n");
        int k = 0;
        for (SlamGraphOptimizer.LandmarkNode lm : r.slam.getLandmarks()) {
            sb.append(k++ > 0 ? ",\n" : "").append("{\"markerId\":").append(lm.markerId).append(",\"name\":\"").append(lm.name).append("\",\"xMeters\":").append(f(lm.x))
              .append(",\"yMeters\":").append(f(lm.y)).append(",\"zMeters\":").append(f(lm.z)).append(",\"yawRad\":0,\"fixedAnchor\":").append(lm.fixedAnchor)
              .append(",\"firstSeenMs\":").append(lm.firstSeenMs).append(",\"sightings\":").append(lm.sightings).append(",\"lastReprojErrorPx\":1.0}");
        }
        sb.append("\n],\n\"markerObservations\": [\n");
        for (int i = 0; i < r.obsLog.size(); i++) {
            double[] o = r.obsLog.get(i);
            sb.append("{\"elapsedMs\":").append(Math.round(o[0] * 1000)).append(",\"markerId\":").append((int) o[1]).append(",\"camTx\":").append(f(o[2])).append(",\"camTy\":0,\"camTz\":").append(f(o[3]))
              .append(",\"distanceMeters\":").append(f(o[4])).append(",\"reprojErrorPx\":1.0}").append(i + 1 < r.obsLog.size() ? ",\n" : "\n");
        }
        sb.append("],\n\"imuSampleCount\": ").append(r.imu.size()).append(",\n\"imuSamples\": [\n");
        for (int i = 0; i < r.imu.size(); i++) {
            double[] s = r.imu.get(i);
            sb.append("{\"timestampNs\":").append(Math.round(s[0] * 1e9)).append(",\"elapsedMs\":").append(Math.round(s[0] * 1000)).append(",\"type\":\"").append(s[1] == 1 ? "GYRO" : "ACC")
              .append("\",\"x\":").append(f(s[2])).append(",\"y\":").append(f(s[3])).append(",\"z\":").append(f(s[4])).append("}").append(i + 1 < r.imu.size() ? ",\n" : "\n");
        }
        sb.append("]\n}\n");
        return sb.toString();
    }
}
