package org.firstinspires.ftc.teamcode.pedroPathing;

import java.util.HashMap;
import java.util.Map;

/**
 * Field map: AprilTag id -> (x, y) in inches, in the same frame the robot's pose uses.
 *
 * Two layers on purpose:
 *   - BAKED is the fixed map, measured once and committed. Matches should read from here.
 *   - LEARNED is filled at runtime by FieldAim's trilateration. It is what you log, then paste
 *     into BAKED once the numbers stop moving.
 *
 * Replace the placeholder rows below with the measured ones. Until a tag has a position, the
 * aim falls back to vision only for that tag.
 */
public final class TagMap {

    /** { tagId, x_in, y_in }. Fill from the logged LEARNED values. */
    public static double[][] BAKED = {
            // {20, -58.4, -55.6},   // official DECODE blue goal, if the field uses it
            // {24, -58.4,  55.6},   // official DECODE red goal
    };

    private static final Map<Integer, double[]> LEARNED = new HashMap<>();

    private TagMap() {}

    public static double[] get(int id) {
        double[] learned = LEARNED.get(id);
        if (learned != null) return learned;
        for (double[] row : BAKED) {
            if (row.length >= 3 && (int) row[0] == id) return new double[]{row[1], row[2]};
        }
        return null;
    }

    public static void put(int id, double x, double y) {
        double[] old = LEARNED.get(id);
        if (old == null) {
            LEARNED.put(id, new double[]{x, y});
        } else {
            // Smooth so one bad fit cannot move the map.
            old[0] = 0.7 * old[0] + 0.3 * x;
            old[1] = 0.7 * old[1] + 0.3 * y;
        }
    }

    public static boolean has(int id) {
        return get(id) != null;
    }

    /** One loggable line per known tag, for copy-paste into BAKED. */
    public static String dump() {
        StringBuilder sb = new StringBuilder();
        for (Map.Entry<Integer, double[]> e : LEARNED.entrySet()) {
            sb.append("TAGMAP id=").append(e.getKey())
              .append(String.format(" x=%.1f y=%.1f; ", e.getValue()[0], e.getValue()[1]));
        }
        return sb.length() == 0 ? "TAGMAP empty" : sb.toString();
    }

    public static int learnedCount() {
        return LEARNED.size();
    }
}
