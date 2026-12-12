package org.firstinspires.ftc.teamcode.pedroPathing;

import android.util.Log;

import com.pedropathing.geometry.Pose;

import java.util.HashMap;
import java.util.Map;

/**
 * Turret aiming from a field map, with the camera as a correction.
 *
 * Odometry is the reference: it always knows where the robot is. Every tag position in
 * TagMap is solved once by range-only trilateration (angles are excluded because they carry
 * the unknown turret angle), then the turret points at the tag from pose alone. Sightings
 * re-anchor the turret's own angle so its dead-reckoning cannot drift away unnoticed.
 *
 * Units: inches, degrees, Pedro pose (CCW positive heading).
 */
public final class FieldAim {

    /** Turret speed at full servo power, deg/s. MEASURE THIS on the bench. */
    public static double RATE_DEG_PER_SEC = 90;
    /** Sign that makes positive power reduce a positive turret angle error. */
    public static double POWER_SIGN = -1;

    public static double KP = 0.030;
    public static double KD = 0.008;
    public static double MAX_POWER = 0.15;
    public static double DEADBAND_DEG = 2.5;
    public static double SLEW_PER_SEC = 1.5;
    public static double MIN_POWER = 0.02;

    public static double ANCHOR_GAIN = 0.35;
    public static double ANCHOR_MAX_RESIDUAL_DEG = 20;

    public static double MIN_RANGE_IN = 15, MAX_RANGE_IN = 200;
    /**
     * Re-solve a tag's position only after the robot has moved this far. A stationary robot sits
     * inside one sighting's 6 in refresh radius, so solving every frame turns range noise into a
     * slowly wandering tag position - and the turret chases it left and right while parked.
     */
    public static double SOLVE_MOVE_IN = 2.0;
    private static final int MAX_SIGHTINGS = 24;

    /** One trilateration fit per tag id. */
    private static final class Fit {
        final double[] sx = new double[MAX_SIGHTINGS];
        final double[] sy = new double[MAX_SIGHTINGS];
        final double[] sd = new double[MAX_SIGHTINGS];
        int n;
        double x = Double.NaN, y = Double.NaN;
    }

    private final Map<Integer, Fit> fits = new HashMap<>();
    private int aimTagId = -1;

    private double deltaDeg = Double.NaN;
    private boolean anchored;

    private double lastErr, deriv, out;
    private long lastNs;

    /** Pose where the tag positions were last solved, so a parked robot cannot refit at one point. */
    private double solveX, solveY;
    private boolean solvedOnce;

    public boolean isAnchored() {
        return anchored;
    }

    /**
     * Anchor without a tag: at match start the robot sits at a known pose and the turret is
     * physically parked backwards, so its world bearing is known. That is enough to swing the
     * turret onto the hive before the first tag is ever seen, which is the whole point - the
     * camera then only has to fine-lock instead of searching.
     *
     * @param turretAngleDeg turret bearing relative to the robot's nose, degrees
     */
    public void seedAnchor(double turretAngleDeg) {
        deltaDeg = wrap180(turretAngleDeg);
        anchored = true;
        lastErr = 0;
        deriv = 0;
        out = 0;
    }

    /** World bearing from the robot to a point, degrees. */
    public static double bearingTo(Pose pose, double wx, double wy) {
        return Math.toDegrees(Math.atan2(wy - pose.getY(), wx - pose.getX()));
    }

    /**
     * Aim at a fixed field point using odometry only - no tag, no map. This is the coarse stage:
     * it puts the hive inside the camera's field of view so the vision loop can fine-lock, instead
     * of the driver having to turn the whole robot.
     */
    public double updateToPoint(Pose pose, double wx, double wy) {
        long now = System.nanoTime();
        double dt = lastNs == 0 ? 0.02 : Math.min((now - lastNs) / 1e9, 0.1);
        lastNs = now;
        if (!anchored) return slew(out, 0, dt);
        double wanted = wrap180(bearingTo(pose, wx, wy) - Math.toDegrees(pose.getHeading()));
        return drive(wanted, dt);
    }

    public double deltaDeg() {
        return deltaDeg;
    }

    public double lastPower() {
        return out;
    }

    public boolean hasTag(int id) {
        return TagMap.has(id);
    }

    /** Bearing from the robot to a mapped tag, degrees; NaN when unknown. */
    public double bearingToTagDeg(Pose pose, int id) {
        double[] p = TagMap.get(id);
        if (p == null) return Double.NaN;
        return Math.toDegrees(Math.atan2(p[1] - pose.getY(), p[0] - pose.getX()));
    }

    public void reset() {
        fits.clear();
        aimTagId = -1;
        deltaDeg = Double.NaN;
        anchored = false;
        lastErr = 0;
        deriv = 0;
        out = 0;
        lastNs = 0;
    }

    /**
     * @param pose    current robot pose (odometry)
     * @param txDeg   tag angle from the camera, positive = right of centre
     * @param rangeIn distance to the tag from the camera, from the tag area
     * @param fresh   true when tx/range came from a new frame
     * @param tagId   the tag being tracked
     * @return servo power
     */
    public double update(Pose pose, double txDeg, double rangeIn, boolean fresh, int tagId) {
        long now = System.nanoTime();
        double dt = lastNs == 0 ? 0.02 : Math.min((now - lastNs) / 1e9, 0.1);
        lastNs = now;

        if (tagId > 0) aimTagId = tagId;

        if (fresh && aimTagId > 0 && rangeIn > MIN_RANGE_IN && rangeIn < MAX_RANGE_IN) {
            Fit fit = fits.computeIfAbsent(aimTagId, k -> new Fit());
            // Only refit after real motion: at one spot, every extra solve is noise.
            if (!solvedOnce || Math.hypot(pose.getX() - solveX, pose.getY() - solveY) > SOLVE_MOVE_IN) {
                addSighting(fit, pose, rangeIn);
                solve(fit, aimTagId);
                solveX = pose.getX();
                solveY = pose.getY();
                solvedOnce = true;
            }
        }

        double[] target = aimTagId > 0 ? TagMap.get(aimTagId) : null;
        if (target == null) {
            out = slew(out, 0, dt);
            return out;
        }

        double bearing = Math.toDegrees(Math.atan2(target[1] - pose.getY(), target[0] - pose.getX()));

        if (fresh) {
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

        // Coarse aim from the map.
        double wanted = wrap180(bearing - Math.toDegrees(pose.getHeading()));
        return drive(wanted, dt);
    }

    /** Shared PD on the turret angle error. `wanted` is the turret bearing relative to the nose. */
    private double drive(double wanted, double dt) {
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

        deltaDeg = wrap180(deltaDeg + out * RATE_DEG_PER_SEC * dt);
        return out;
    }

    // ---- map building ----

    private void addSighting(Fit fit, Pose p, double range) {
        for (int i = 0; i < fit.n; i++) {
            double dx = fit.sx[i] - p.getX(), dy = fit.sy[i] - p.getY();
            if (dx * dx + dy * dy < 36) {     // within 6 in: refresh the range, do not stack
                fit.sd[i] = range;
                return;
            }
        }
        if (fit.n < MAX_SIGHTINGS) {
            fit.sx[fit.n] = p.getX();
            fit.sy[fit.n] = p.getY();
            fit.sd[fit.n] = range;
            fit.n++;
        }
    }

    /** Range-only Gauss-Newton on |G - Si| = di, seeded from the first sighting. */
    private void solve(Fit fit, int tagId) {
        if (fit.n < 3) return;

        double gx = Double.isNaN(fit.x) ? fit.sx[0] : fit.x;
        double gy = Double.isNaN(fit.y) ? fit.sy[0] : fit.y;

        for (int iter = 0; iter < 4; iter++) {
            double a11 = 0, a12 = 0, a22 = 0, b1 = 0, b2 = 0;
            for (int i = 0; i < fit.n; i++) {
                double r = Math.max(5, Math.hypot(gx - fit.sx[i], gy - fit.sy[i]));
                double dr = fit.sd[i] - r;
                if (Double.isNaN(dr)) continue;
                double ux = (gx - fit.sx[i]) / r;
                double uy = (gy - fit.sy[i]) / r;
                a11 += ux * ux;
                a12 += ux * uy;
                a22 += uy * uy;
                b1 += ux * dr;
                b2 += uy * dr;
            }
            double det = a11 * a22 - a12 * a12;
            if (Math.abs(det) < 1e-9) return;      // collinear sightings carry no information
            gx += (a22 * b1 - a12 * b2) / det;
            gy += (a11 * b2 - a12 * b1) / det;
        }

        if (Math.abs(gx) > 500 || Math.abs(gy) > 500) return;
        fit.x = gx;
        fit.y = gy;
        TagMap.put(tagId, gx, gy);
    }

    /** Log one line per second so the learned map can be pasted into TagMap.BAKED. */
    public void logMap() {
        Log.i("TAGMAP", TagMap.dump() + " tags=" + TagMap.learnedCount());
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
