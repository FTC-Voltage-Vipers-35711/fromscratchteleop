package org.firstinspires.ftc.teamcode.pedroPathing;

/**
 * Field geometry in the same frame as the robot pose: Pedro inches, heading CCW from +X, 0..144.
 *
 * START poses are VERIFIED — they are the first waypoints of the working autonomous paths
 * (RedAutoLoadingZone / BlueAutoLoadingZone, driven on the field 2026-11-21).
 *
 * HIVE points are NOT verified. The camera's learned tag map is unusable (range-only trilateration
 * from a short baseline produced tag positions 70 in apart and one off the field), so the hive point
 * is a configured constant instead: adjust it in Panels while the robot sits where it shoots, or
 * press LEARN HIVE (pad 2 Y) and read the logged bearing. Once a point makes the turret land within
 * a few degrees of the tag, bake it here.
 */
public final class FieldMap {

    /** { x_in, y_in, heading_deg } — where the robot is placed at the start of a match. */
    public static final double[] START_RED = {61, 132, 270};
    public static final double[] START_BLUE = {83, 12, 90};

    /**
     * Where the hive is, per alliance. Both currently point at the same structure: this layout is
     * shot from the same corner by both alliances and only the tag set changes.
     */
    public static double BLUE_HIVE_X = 14, BLUE_HIVE_Y = 120;
    public static double RED_HIVE_X = 14, RED_HIVE_Y = 120;

    /** Flip if the turret's zero is not "pointing at the robot's tail". */
    public static double TURRET_HOME_DEG = 180;

    private FieldMap() {}

    public static double[] start(boolean blue) {
        return blue ? START_BLUE : START_RED;
    }

    public static double hiveX(boolean blue) {
        return blue ? BLUE_HIVE_X : RED_HIVE_X;
    }

    public static double hiveY(boolean blue) {
        return blue ? BLUE_HIVE_Y : RED_HIVE_Y;
    }

    /** True when the hive point is still a guess, so telemetry can say so out loud. */
    public static boolean hiveUnverified() {
        return BLUE_HIVE_X == 14 && BLUE_HIVE_Y == 120;
    }
}
