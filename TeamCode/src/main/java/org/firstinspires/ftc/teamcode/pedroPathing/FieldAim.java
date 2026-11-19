package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.geometry.Pose;

/**
 * Coarse turret aiming from odometry, with the Limelight only trimming.
 *
 * The problem this solves: the turret has no encoder, so its absolute angle is unknown, and
 * vision alone is bad at searching (a blind sweep over a 54 degree field of view takes forever).
 * Odometry always knows where the robot is, so if the goal's field position is known, the turret
 * can be pointed at it with no vision at all; the camera then only has to correct drift.
 *
 * Two unknowns get solved here:
 *   1. The goal's field position, by range-only trilateration from sightings (range comes from
 *      the tag area). Angles are deliberately NOT used: they carry the unknown turret angle, so
 *      folding them in would bake turret drift into the goal position.
 *   2. The turret's own angle, anchored from a sighting:
 *          delta = (bearing to goal) - (robot heading) + tx
 *      and then integrated from commanded power between sightings.
 *
 * Everything here is metres-free: inches and degrees, Pedro pose conventions (CCW positive).
 */
public final class FieldAim {

    /** Turret speed at full servo power, degrees per second. MEASURE THIS. */
    public static double RATE_DEG_PER_SEC = 90;
    /** Sign that makes a positive power reduce a positive turret-angle error. */
    public static double POWER_SIGN = -1;

    public static double KP = 0.030;
    public static double KD = 0.008;
    public static double MAX_POWER = 0.15;
    public static double DEADBAND_DEG = 2.5;
    public static double SLEW_PER_SEC = 1.5;
    public static double MIN_POWER = 0.02;

    /** Re-anchor the turret angle from a sighting with this gain (slew, never a jump). */
    public static double ANCHOR_GAIN = 0.35;
    /** Drop the anchor if a sighting disagrees with the model by more than this. */
    public static double ANCHOR_MAX_RESIDUAL_DEG = 20;
    /** Range sanity window for a sighting to be used for trilateration. */
    public static double MIN_RANGE_IN = 15, MAX_RANGE_IN = 200;

    private static final int MAX_SIGHTINGS = 24;

    private double goalX = Double.NaN, goalY = Double.NaN;
    private final double[] sx = new double[MAX_SIGHTINGS];
    private final double[] sy = new double[MAX_SIGHTINGS];
    private final double[] sd = new double[MAX_SIGHTINGS];
    private int sightingCount;
    /** Sightings are only valid for the tag they came from; switching tags restarts the fit. */
    private int goalTagId = Integer.MIN_VALUE;

    /** Turret angle relative to the robot. NaN until a sighting anchors it. */
    private double deltaDeg = Double.NaN;
    private boolean anchored;

    private double lastErr, deriv, out;
    private long lastNs;

    public boolean hasGoal() {
        return !Double.isNaN(goalX);
    }

    public boolean isAnchored() {
        return anchored;
    }

    public double goalX() {
        return goalX;
    }

    public double goalY() {
        return goalY;
    }

    public double deltaDeg() {
        return deltaDeg;
    }

    public int sightingCount() {
        return sightingCount;
    }

    public double lastPower() {
        return out;
    }

    public void reset() {
        goalX = Double.NaN;
        goalY = Double.NaN;
        sightingCount = 0;
        deltaDeg = Double.NaN;
        anchored = false;
        lastErr = 0;
        deriv = 0;
        out = 0;
        lastNs = 0;
    }

    /** Skip trilateration when the goal position is already known (e.g. from the field map). */
    public void setGoal(double x, double y) {
        goalX = x;
        goalY = y;
    }

    /** Bearing from the robot to the goal, degrees, or NaN without a goal. */
    public double goalBearingDeg(Pose pose) {
        if (!hasGoal()) return Double.NaN;
        return Math.toDegrees(Math.atan2(goalY - pose.getY(), goalX - pose.getX()));
    }

    /**
     * @param pose        current robot pose
     * @param txDeg       tag angle from the camera, degrees (positive = right of centre)
     * @param rangeIn     distance to the tag from the camera, inches (from tag area)
     * @param tagFresh    true when tx/range came from a fresh frame
     * @return servo power
     */
    public double update(Pose pose, double txDeg, double rangeIn, boolean tagFresh) {
        return update(pose, txDeg, rangeIn, tagFresh, Integer.MIN_VALUE);
    }

    public double update(Pose pose, double txDeg, double rangeIn, boolean tagFresh, int tagId) {
        long now = System.nanoTime();
        double dt = lastNs == 0 ? 0.02 : Math.min((now - lastNs) / 1e9, 0.1);
        lastNs = now;

        if (tagId != Integer.MIN_VALUE && tagId != goalTagId) {
            // Different tag means a different structure: throw away the old fit.
            goalTagId = tagId;
            sightingCount = 0;
            goalX = Double.NaN;
            goalY = Double.NaN;
            anchored = false;
            deltaDeg = Double.NaN;
        }

        if (tagFresh && rangeIn > MIN_RANGE_IN && rangeIn < MAX_RANGE_IN) {
            addSighting(pose, rangeIn);
            solveGoal();
        }

        // Everything below needs the goal; without it this is blind and must do nothing.
        if (!hasGoal()) {
            out = slew(out, 0, dt);
            return out;
        }

        double bearing = goalBearingDeg(pose);

        if (tagFresh) {
            // Anchor the turret's own angle from this sighting, slewing rather than jumping.
            double heading = Math.toDegrees(pose.getHeading());
            double anchor = wrap180(bearing - heading + txDeg);
            if (!anchored) {
                deltaDeg = anchor;
                anchored = true;
            } else {
                double residual = wrap180(anchor - deltaDeg);
                if (Math.abs(residual) < ANCHOR_MAX_RESIDUAL_DEG) {
                    deltaDeg = wrap180(deltaDeg + ANCHOR_GAIN * residual);
                }
            }
        }

        if (!anchored) {
            out = slew(out, 0, dt);
            return out;
        }

        // Coarse aim: where the turret should be versus where it is.
        double headingDeg = Math.toDegrees(pose.getHeading());
        double wanted = wrap180(bearing - headingDeg);
        double err = wrap180(wanted - deltaDeg);

        if (Math.abs(err) <= DEADBAND_DEG) {
            lastErr = err;
            deriv = 0;
            out = slew(out, 0, dt);
        } else {
            double rawDeriv = (err - lastErr) / dt;
            deriv = 0.6 * deriv + 0.4 * rawDeriv;
            lastErr = err;
            double cmd = POWER_SIGN * (KP * err + KD * deriv);
            cmd = clamp(cmd, -MAX_POWER, MAX_POWER);
            if (Math.abs(cmd) > 1e-4 && Math.abs(cmd) < MIN_POWER) cmd = Math.signum(cmd) * MIN_POWER;
            out = slew(out, cmd, dt);
        }

        // Integrate the turret angle from what we actually commanded.
        deltaDeg = wrap180(deltaDeg + out * RATE_DEG_PER_SEC * dt);
        return out;
    }

    // ---- goal solving ----

    private void addSighting(Pose p, double range) {
        // Replace a near-duplicate position instead of stacking the same point.
        for (int i = 0; i < sightingCount; i++) {
            double dx = sx[i] - p.getX(), dy = sy[i] - p.getY();
            if (dx * dx + dy * dy < 36) {              // within 6 in: update the range
                sd[i] = range;
                return;
            }
        }
        if (sightingCount < MAX_SIGHTINGS) {
            sx[sightingCount] = p.getX();
            sy[sightingCount] = p.getY();
            sd[sightingCount] = range;
            sightingCount++;
        }
    }

    /**
     * Range-only trilateration: |G - Si| = di. Subtracting row i from row 0 linearises it into a
     * 2x2 least squares, re-linearised about the current estimate a few times.
     */
    private void solveGoal() {
        if (sightingCount < 3) return;

        double gx = Double.isNaN(goalX) ? sx[0] : goalX;
        double gy = Double.isNaN(goalY) ? sy[0] : goalY;

        for (int iter = 0; iter < 4; iter++) {
            double a11 = 0, a12 = 0, a22 = 0, b1 = 0, b2 = 0;
            for (int i = 1; i < sightingCount; i++) {
                double r = Math.max(5, Math.hypot(gx - sx[i], gy - sy[i]));
                double dr = sd[i] - r;                 // how wrong the range is at this guess
                if (Double.isNaN(dr)) continue;
                double ux = (gx - sx[i]) / r;
                double uy = (gy - sy[i]) / r;
                // Jacobian row: d|G-Si|/dG = unit vector
                a11 += ux * ux;
                a12 += ux * uy;
                a22 += uy * uy;
                b1 += ux * dr;
                b2 += uy * dr;
            }
            double det = a11 * a22 - a12 * a12;
            if (Math.abs(det) < 1e-9) return;          // collinear sightings: no information
            gx += (a22 * b1 - a12 * b2) / det;
            gy += (a11 * b2 - a12 * b1) / det;
        }

        if (Math.abs(gx) > 400 || Math.abs(gy) > 400) return;   // nonsense, keep the old goal
        goalX = gx;
        goalY = gy;
    }

    private double slew(double current, double target, double dt) {
        double maxStep = SLEW_PER_SEC * dt;
        return current + clamp(target - current, -maxStep, maxStep);
    }

    private static double wrap180(double deg) {
        while (deg > 180) deg -= 360;
        while (deg <= -180) deg += 360;
        return deg;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
