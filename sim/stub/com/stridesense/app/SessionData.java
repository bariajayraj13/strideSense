package com.stridesense.app;

/** Minimal stand-in for the Android-dependent SessionData so the optimizer can be compiled on a PC. */
final class SessionData {
    static final class MarkerPoint {
        int markerId; String name; double xMeters, yMeters, zMeters, yawRad; boolean fixedAnchor;
        MarkerPoint(int markerId, String name, double x, double y, double z, double yaw, boolean fixedAnchor, long firstSeenMs) {
            this.markerId = markerId; this.name = name; this.xMeters = x; this.yMeters = y; this.zMeters = z;
            this.yawRad = yaw; this.fixedAnchor = fixedAnchor;
        }
    }
}
