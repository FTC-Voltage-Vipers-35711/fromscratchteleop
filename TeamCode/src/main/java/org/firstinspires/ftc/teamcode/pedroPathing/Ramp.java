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

    /** Power the first instant of a leg. Low enough that the belts break away instead of slipping. */
    public static double START = 0.05;
    /** Seconds to climb from START to 1.0. */
    public static double SECONDS = 4.0;

    private static long startNano = System.nanoTime();

    private Ramp() {}

    /** Call right before followPath(), so each leg gets its own climb. */
    public static void reset() {
        startNano = System.nanoTime();
    }

    /**
     * START at reset, climbing to 1.0 at SECONDS.
     * Exponential (equal ratio per second) so the beginning is the gentlest part: at 1 s it is only
     * ~0.16, at 2 s ~0.47, full at 4 s.
     */
    public static double power() {
        double t = (System.nanoTime() - startNano) / 1e9;
        if (t <= 0) return START;
        if (t >= SECONDS) return 1.0;
        return START * Math.pow(1.0 / START, t / SECONDS);
    }

    /** Cap the follower's drivetrain power. Call before follower.update(). */
    public static void apply(Follower follower) {
        follower.setMaxPower(power());
    }
}
