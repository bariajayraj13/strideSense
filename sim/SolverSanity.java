package com.stridesense.app;

/** Sanity checks: the solver must behave correctly in limiting cases. */
public final class SolverSanity {
    static void report(String label, SlamSimulation.Cfg c, int trials) {
        double raw = 0, sl = 0, rawF = 0, slF = 0, mk = 0;
        for (int s = 0; s < trials; s++) {
            SlamSimulation.Result b = SlamSimulation.run(c, 300 + s, false);
            SlamSimulation.Result r = SlamSimulation.run(c, 300 + s, true);
            raw += b.rawAte; sl += r.slamAte; rawF += b.rawFinal; slF += r.slamFinal; mk += Double.isNaN(r.markerErrMean) ? 0 : r.markerErrMean;
        }
        System.out.printf("%-46s rawATE=%.3f slamATE=%.3f | rawFinal=%.3f slamFinal=%.3f | markerErr=%.3f%n", label, raw / trials, sl / trials, rawF / trials, slF / trials, mk / trials);
    }
    public static void main(String[] a) {
        // 1. Perfect VIO, perfect detections -> output must equal truth (solver must not corrupt a consistent graph)
        SlamSimulation.Cfg c = SlamSimulation.rectLoop("perfect");
        c.scaleMean = 0; c.scaleStd = 0; c.yawBiasStd = 0; c.yawWalkStd = 0; c.stepNoise = 0; c.obsSigmaBase = 0; c.obsSigmaPerM = 0; c.outlierProb = 0;
        report("1 perfect VIO + perfect detections", c, 5);

        // 2. Strong heading drift, very accurate detections -> markers must pull the trajectory back
        c = SlamSimulation.rectLoop("strong-drift");
        c.scaleMean = 0.03; c.scaleStd = 0.0; c.yawBiasStd = 0.012; c.yawWalkStd = 0.0; c.stepNoise = 0.0;
        c.obsSigmaBase = 0.005; c.obsSigmaPerM = 0.003; c.outlierProb = 0;
        report("2 strong drift + accurate detections", c, 10);

        // 3. Same, but only 2 markers at the start wall (no loop evidence at the end besides revisit)
        c = SlamSimulation.rectLoop("strong-drift-noisy");
        c.scaleMean = 0.03; c.scaleStd = 0.0; c.yawBiasStd = 0.012; c.yawWalkStd = 0.0; c.stepNoise = 0.0;
        c.obsSigmaBase = 0.03; c.obsSigmaPerM = 0.02; c.outlierProb = 0;
        report("3 strong drift + realistic detection noise", c, 10);

        // 4. Typical drift, realistic noise, with outliers 5%
        c = SlamSimulation.rectLoop("outliers");
        c.outlierProb = 0.05;
        report("4 typical drift + 5% outlier detections", c, 10);

        // 5. Long walk, ~3 laps => many poses (checks keyframe thinning + runtime)
        c = SlamSimulation.rectLoop("long");
        c.path = new double[][]{{0,0},{0,4},{3,4},{3,0},{0,0},{0,4},{3,4},{3,0},{0,0},{0,4},{3,4},{3,0},{0,0},{0,1.6},{0,0}};
        report("5 three laps (long run)", c, 5);
    }
}
