package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.follower.Follower;

/**
 * Belt-drive power ramp. The belts slip when power steps to full instantly, so every
 * path start caps the follower's power at a 0 -> 1 climb instead.
 *
 * TeleOp joystick ramps live in Tuning / PidDriveTeleOp; this is for anything that drives
 * through followPath (autonomous legs, manual tuners).
 */
public final class Ramp {

    /** Seconds to climb from 0 to full power. */
    public static double SECONDS = 1.0;

    private static long startNano = System.nanoTime();

    private Ramp() {}

    /** Call right before followPath(), so each leg gets its own 0 -> 1 climb. */
    public static void reset() {
        startNano = System.nanoTime();
    }

    /** 0 at reset, 1 after SECONDS. */
    public static double power() {
        return Math.min(1.0, (System.nanoTime() - startNano) / 1e9 / SECONDS);
    }

    /** Cap the follower's drivetrain power. Call before follower.update(). */
    public static void apply(Follower follower) {
        follower.setMaxPower(power());
    }
}
