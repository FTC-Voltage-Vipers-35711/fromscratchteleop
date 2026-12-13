package org.firstinspires.ftc.teamcode.pedroPathing;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Fixed-hood shooter math + an empirical distance -> flywheel table.
 *
 * The hood is a set angle (no actuator), so the only shot variable is flywheel speed.
 *   - Table (preferred): measured distance -> RPM rows, linearly interpolated.
 *   - Ballistic estimate (fallback, drag ignored): required surface speed for the fixed
 *     hood angle, converted to RPM through the flywheel diameter.
 *
 * Distance comes from the Limelight tag area: d = DIST_K / sqrt(ta). Get DIST_K by holding
 * a tag at a known distance and running
 *   python3 tools/ll_debug.py --calibrate <inches>
 *
 * {@code @Configurable}: DIST_K and the table are live-editable in Panels while the robot runs,
 * so a tape-measure calibration does not need a rebuild.
 */
@Configurable
public final class ShooterCalc {

    /** in/s^2 */
    public static final double G = 386.09;

    /**
     * Calibration constant for d = DIST_K / sqrt(ta). 0 = not calibrated.
     *
     * Same 3.25 in tags on both hives, but the measured constant still differs: a tag on an
     * angled face is foreshortened, and area-based range inherits it as a constant scale error.
     * Measured 2026-11-21 with a tape from the LENS:
     *   blue  48 -> 48.0, 72 -> 72.0   => 3.57
     *   red   48 -> ta 0.00435 (3.166), 72 -> ta 0.00203 (3.244)  => 3.20
     * Both are only valid while that hive's tag mount stays put. Verify after any remount.
     */
    public static double DIST_K = 3.57;
    public static double DIST_K_RED = 3.20;

    /** Closest range the shooter can actually score from, inches. Below this it does not matter. */
    public static double SHOT_MIN_RANGE_IN = 45;

    // ---- Fixed hood geometry ----
    /** Hood angle above horizontal, degrees. Measure once; it does not move. */
    public static double HOOD_ANGLE_DEG = 45;
    /** Height difference from the ball exit to the tag centre, inches. */
    public static double TAG_HEIGHT_ABOVE_EXIT_IN = 12;
    /** Flywheel diameter, inches (measure the contact surface). */
    public static double FLYWHEEL_DIAMETER_IN = 4.0;
    /**
     * Real drivetrains lose speed to compression and slip. The measured table sits about
     * 4.4x above the ideal projectile number, so the estimate is scaled by this.
     */
    public static double BALLISTIC_SCALE = 4.4;

    /**
     * Measured shots from the real robot: { distance_in, wheel_rpm }.
     * RPM, not power: open-loop power drifted ~20 % between sessions (belt slip, motor heat,
     * load), so the flywheel runs closed loop on the encoder and the table holds speed instead.
     *
     * The band starts at SHOT_MIN_RANGE_IN (45): inside that, no flywheel speed reliably reaches
     * the hive, so there is nothing to tune there and rows below it are wasted effort.
     * Current rows are the old power guesses evaluated on the same curve, still PLACEHOLDERS.
     */
    public static double[][] TABLE = {
            {48, 2280},   // close-range clamp
            {53, 2260},   // MEASURED 2026-12-12 @ 52.7 in (8 shots)
            {58, 2215},   // MEASURED 2026-12-12 @ 57.3-60.8 in (17 shots)
            {64, 2195},   // MEASURED 2026-12-13 closed-loop @ 63.7 in (11 shots, 2186-2207 rpm)
            {70, 2280},   // MEASURED 2026-12-13 closed-loop @ 68-72 in (19 shots, 2200-2314 rpm)
            {80, 2320},   // far-range extrapolation
    };
    // Not monotonic on purpose: fixed hood means the near shot needs MORE wheel speed to reach the
    // same target height (48 -> 2679 rpm, 60 -> 2625 rpm). Do not "smooth" this into a line.

    /** Distance from a Limelight tag area: d = DIST_K / sqrt(ta). -1 when not calibrated. */
    public static double distanceFromArea(double ta) {
        if (ta <= 0 || DIST_K <= 0) return -1;
        return DIST_K / Math.sqrt(ta);
    }

    /** Flywheel power at a given distance from the measured table. NaN when unset. */
    public static double powerForDistance(double distIn) {
        // RANGE_POWER mode is the encoder-dead fallback, so this must be a 0..1 power.
        double rpm = rpmForDistance(distIn);
        if (Double.isNaN(rpm)) return Double.NaN;
        return rpm / CompetitionTeleOp.SHOOTER_RPM_AT_FULL_POWER;
    }

    public static double rpmForDistance(double distIn) {
        if (TABLE == null || TABLE.length == 0 || distIn <= 0) return Double.NaN;
        if (distIn <= TABLE[0][0]) return TABLE[0][1];
        int last = TABLE.length - 1;
        if (distIn >= TABLE[last][0]) return TABLE[last][1];
        for (int i = 0; i < last; i++) {
            double d0 = TABLE[i][0], d1 = TABLE[i + 1][0];
            if (distIn >= d0 && distIn <= d1) {
                double t = (distIn - d0) / (d1 - d0);
                return TABLE[i][1] + t * (TABLE[i + 1][1] - TABLE[i][1]);
            }
        }
        return TABLE[last][1];
    }

    /** Ballistic estimate of the RPM needed at the fixed hood angle. NaN if unreachable. */
    public static double rpmForDistanceBallistic(double distIn) {
        double v = speedForHood(distIn, TAG_HEIGHT_ABOVE_EXIT_IN, HOOD_ANGLE_DEG);
        return BALLISTIC_SCALE * rpmForSurfaceSpeed(v, FLYWHEEL_DIAMETER_IN);
    }

    /** Flywheel surface speed (in/s) to hit `heightIn` at `distIn` with this hood angle. */
    public static double speedForHood(double distIn, double heightIn, double hoodDeg) {
        double t = Math.toRadians(hoodDeg);
        double denom = 2 * Math.cos(t) * Math.cos(t) * (distIn * Math.tan(t) - heightIn);
        if (denom <= 0 || distIn <= 0) return Double.NaN;
        return Math.sqrt(G * distIn * distIn / denom);
    }

    /** Hood angle (deg) for a given surface speed, low arc. NaN if unreachable. */
    public static double hoodForSpeed(double distIn, double heightIn, double speedInPerSec) {
        if (distIn <= 0 || speedInPerSec <= 0) return Double.NaN;
        double c = G * distIn * distIn / (2 * speedInPerSec * speedInPerSec);
        double disc = distIn * distIn - 4 * c * (heightIn + c);
        // Exact 45-degree solutions land on disc == 0; rounding can make it a hair negative.
        if (disc < 0 && disc > -1e-6 * distIn * distIn) disc = 0;
        if (disc < 0) return Double.NaN;
        double u1 = (distIn - Math.sqrt(disc)) / (2 * c);   // low arc
        double u2 = (distIn + Math.sqrt(disc)) / (2 * c);   // high arc
        double u = u1 > 0 ? u1 : u2;
        return Math.toDegrees(Math.atan(u));
    }

    /** RPM of a flywheel of the given diameter (inches) for a surface speed (in/s). */
    public static double rpmForSurfaceSpeed(double speedInPerSec, double wheelDiameterIn) {
        if (wheelDiameterIn <= 0) return Double.NaN;
        return speedInPerSec * 60.0 / (Math.PI * wheelDiameterIn);
    }
}
