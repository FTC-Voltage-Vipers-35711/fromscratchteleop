package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.follower.Follower;

/**
 * Belt-drive power ramp. The belts slip when power steps up too fast, and they slip worst in the
 * first half second of a leg, so this starts very low and climbs exponentially.
 *
 * TeleOp joystick ramps live in CompetitionTeleOp; this is for anything that drives through
 * followPath (autonomous legs, manual tuners).
 */
public final class Ramp {

    // Same shape as the TeleOp drive ramp (0.05 -> 0.80 over 6 s, exponential), so autonomous
    // legs launch exactly like the driver's stick does.
    /** Power the first instant of a leg. Low enough that the belts break away instead of slipping. */
    public static double START = 0.05;
    /** Top power the ramp is allowed to reach. */
    public static double END = 0.80;
    /** Seconds to climb from START to END. */
    public static double SECONDS = 6.0;

    private static long startNano = System.nanoTime();

    private Ramp() {}

    /** Call right before followPath(), so each leg gets its own climb. */
    public static void reset() {
        startNano = System.nanoTime();
    }

    /**
     * START at reset, climbing to END at SECONDS.
     * Exponential (equal ratio per second) so the beginning is the gentlest part: 0.05 -> 0.08 at
     * 1 s, 0.18 at 2 s, 0.38 at 3 s, 0.80 at 6 s.
     */
    public static double power() {
        double t = (System.nanoTime() - startNano) / 1e9;
        if (t <= 0) return START;
        if (t >= SECONDS) return END;
        return START * Math.pow(END / START, t / SECONDS);
    }

    /** Cap the follower's drivetrain power. Call before follower.update(). */
    public static void apply(Follower follower) {
        follower.setMaxPower(power());
    }
}
