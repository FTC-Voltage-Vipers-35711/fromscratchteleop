package org.firstinspires.ftc.teamcode.pedroPathing;

/**
 * Turret hooded-shooter math + an empirical lookup table.
 *
 * Two ways to get hood angle and flywheel speed:
 *   1. Table (preferred): measured distance -> hood deg + RPM rows, linearly interpolated.
 *      Fill TABLE with real shots; everything else already reads from it.
 *   2. Ballistic estimate (fallback, drag ignored): exact projectile math for a hood angle
 *      or a flywheel speed. Good for a starting point, not for a real shot.
 *
 * Distance comes from the Limelight tag area: d = DIST_K / sqrt(ta), where ta is the tag's
 * fraction of the image. Get DIST_K by holding a tag at a known distance and running
 *   python3 tools/ll_debug.py --calibrate <inches>
 */
public final class ShooterCalc {

    /** in/s^2 */
    public static final double G = 386.09;

    /** Calibration constant for d = DIST_K / sqrt(ta). 0 = not calibrated. */
    public static double DIST_K = 0;

    /**
     * Measured shots: { distance_in, hood_deg, flywheel_rpm }.
     * Replace these placeholder rows with real data. Keep them sorted by distance.
     */
    public static double[][] TABLE = {
            // {distance_in, hood_deg, rpm}
            {24, 45, 3000},
            {48, 30, 3400},
            {72, 20, 3800},
            {96, 15, 4200},
    };

    private ShooterCalc() {}

    /** Distance in inches from tag area fraction (0..1). Returns -1 when uncalibrated. */
    public static double distanceFromArea(double ta) {
        if (ta <= 0 || DIST_K <= 0) return -1;
        return DIST_K / Math.sqrt(ta);
    }

    /** Flywheel surface speed (in/s) needed to hit `heightIn` at `distIn` with this hood angle. */
    public static double speedForHood(double distIn, double heightIn, double hoodDeg) {
        double t = Math.toRadians(hoodDeg);
        double denom = 2 * Math.cos(t) * Math.cos(t) * (distIn * Math.tan(t) - heightIn);
        if (denom <= 0 || distIn <= 0) return Double.NaN;
        return Math.sqrt(G * distIn * distIn / denom);
    }

    /** Hood angle (deg) for a given flywheel surface speed (in/s), low arc. NaN if unreachable. */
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

    /** Hood angle (deg) for a distance, from TABLE. Clamps to the ends. NaN if the table is empty. */
    public static double hoodForDistance(double distIn) {
        return lookup(distIn, 1);
    }

    /** Flywheel RPM for a distance, from TABLE. Clamps to the ends. NaN if the table is empty. */
    public static double rpmForDistance(double distIn) {
        return lookup(distIn, 2);
    }

    private static double lookup(double distIn, int column) {
        if (TABLE == null || TABLE.length == 0 || distIn <= 0) return Double.NaN;
        if (distIn <= TABLE[0][0]) return TABLE[0][column];
        int last = TABLE.length - 1;
        if (distIn >= TABLE[last][0]) return TABLE[last][column];
        for (int i = 0; i < last; i++) {
            double d0 = TABLE[i][0], d1 = TABLE[i + 1][0];
            if (distIn >= d0 && distIn <= d1) {
                double t = (distIn - d0) / (d1 - d0);
                return TABLE[i][column] + t * (TABLE[i + 1][column] - TABLE[i][column]);
            }
        }
        return TABLE[last][column];
    }
}
