package org.firstinspires.ftc.teamcode.pedroPathing;

/**
 * Slew limiter for the turret angle. Pure math, no hardware, so it can be checked on a laptop.
 *
 * Servos (especially two high-torque Axon MAX MK2 on one rail) draw a current spike on a big
 * jump, brown out, and then lag or reboot for about a second. Commanding the angle in small
 * increments instead keeps the current low and the motion predictable.
 */
public final class TurretSlew {

    private TurretSlew() {}

    /** Move `current` toward `target` by at most degPerSec*dt. Never overshoots. */
    public static double step(double current, double target, double degPerSec, double dtSeconds) {
        double maxStep = Math.abs(degPerSec) * Math.max(dtSeconds, 0);
        double delta = target - current;
        if (delta > maxStep) delta = maxStep;
        if (delta < -maxStep) delta = -maxStep;
        return current + delta;
    }
}
