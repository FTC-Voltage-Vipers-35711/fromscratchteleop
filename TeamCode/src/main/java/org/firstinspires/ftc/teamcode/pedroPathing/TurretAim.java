package org.firstinspires.ftc.teamcode.pedroPathing;

/**
 * Turret aim, rewritten 2026-11-18 after the previous version (probe + box + adaptive gain +
 * far zone + dead-reckoned limits + tag memory) kept fighting itself: it would find a tag and
 * then drive away from it.
 *
 * One loop, nothing else:
 *   - proportional + damped-derivative on the tag angle
 *   - deadband, so it stops cleanly instead of buzzing
 *   - output slew, so the servo never gets a step
 *   - fixed direction constant, set once on the bench instead of self-probing in a match
 *   - slow search sweep only after the tag has been gone for SEARCH_DELAY_MS
 *
 * No encoders exist on these servos, so there is no angle estimate and no travel guard here:
 * a dead-reckoned limit was guessing, and when it guessed wrong it silently stopped the aim.
 */
public final class TurretAim {

    /**
     * +1 if positive servo power reduces a positive tx error.
     * Measured wrong on the robot 2026-11-18: with err=+24 and power=+0.45, tx never fell, so
     * positive power moves the turret AWAY from the tag. Hence -1.
     */
    public static double AIM_DIR = -1;

    public static double KP = 0.030;          // power per degree of error
    public static double KD = 0.010;          // power per (degree/second)
    public static double MAX_POWER = 0.22;   // 0.15 was too slow to lock; 0.35 browned out the 5V rail
    /** Inside this the turret stops. */
    public static double DEADBAND_DEG = 2.5;
    /** Maximum change of servo power per second: stops any step and any slam. */
    public static double SLEW_PER_SEC = 1.5;
    /** Derivative filter weight on the previous value (higher = smoother). */
    public static double DERIV_FILTER = 0.6;

    public static double MANUAL_POWER = 0.18;

    // ---- Travel guard ----
    /**
     * The turret's home is BACKWARDS (shooter points opposite the intake). It may swing this far
     * either side of that home and no further, so it can never spin round to the front.
     * There is no encoder, so the angle is dead-reckoned from commanded power.
     */
    public static boolean LIMITS_ENABLED = true;
    public static double LIMIT_DEG = 90;
    /** Turret degrees per second at full servo power. Measure it. */
    public static double DEG_PER_SEC = 90;

    // Search sweep when the tag is gone. Off: blind sweeping was not finding anything.
    public static boolean SEARCH_ENABLED = false;
    public static double SEARCH_POWER = 0.10;
    public static double SEARCH_DELAY_MS = 700;
    /** A sweep shorter than the FOV cannot find anything it did not already see. */
    public static double SEARCH_SWITCH_MS = 1600;
    /** Keep commanding the last error this long between camera frames (vision is 20 Hz). */
    public static double MAX_HOLD_MS = 100;
    /** Continuous servos ignore very small commands; anything non-zero gets at least this. */
    public static double MIN_POWER = 0.02;

    // ---- Stall (mechanical stop) detection ----
    /** If the error has not improved by this much in STALL_MS, assume a stop and back off. */
    public static double STALL_MS = 600;
    public static double STALL_IMPROVE_DEG = 1.0;
    /** How long to stop after a stall before trying again. */
    public static double STALL_BACKOFF_MS = 400;

    /** Dead-reckoned angle from the backwards home position. */
    private double angleDeg;
    private long lastAngleNs;
    private boolean atLimit;

    private double lastErr;
    private double deriv;
    private double out;              // last commanded power (slew state)
    private long lastNs;

    private long lastFreshNs;
    private long lastImproveNs;
    private double bestErr;
    private long stallUntilNs;
    private double searchDir = 1;
    private long searchSwitchNs;
    private boolean searching;

    public void reset() {
        angleDeg = 0;
        lastAngleNs = 0;
        atLimit = false;
        lastErr = 0;
        lastImproveNs = 0;
        bestErr = 0;
        stallUntilNs = 0;
        deriv = 0;
        out = 0;
        lastNs = 0;
        lastFreshNs = 0;
        searchDir = 1;
        searchSwitchNs = 0;
        searching = false;
    }

    /** Dead-reckoned turret angle, degrees from the backwards home. */
    public double angleDeg() {
        return angleDeg;
    }

    /** True when the command was cut because the turret is at its +/-LIMIT_DEG stop. */
    public boolean atLimit() {
        return atLimit;
    }

    /** Re-zero the angle estimate: park the turret pointing backwards and call this. */
    public void zeroAngle() {
        angleDeg = 0;
        lastAngleNs = 0;
        atLimit = false;
    }

    /** True while it is backing off a mechanical stop. */
    public boolean isStalled() {
        return stallUntilNs != 0 && System.currentTimeMillis() < stallUntilNs;
    }

    /** True while it is sweeping for a tag instead of tracking one. */
    public boolean isSearching() {
        return searching;
    }

    public double lastPower() {
        return out;
    }

    /**
     * @param errDeg  tag angle error: tx minus the aim offset, degrees
     * @param fresh   true when this error came from a fresh camera frame
     * @return servo power for this loop
     */
    public double update(double errDeg, boolean fresh) {
        long now = System.nanoTime();
        double dt = lastNs == 0 ? 0.02 : Math.min((now - lastNs) / 1e9, 0.1);
        lastNs = now;

        if (!fresh) {
            // Losing a frame for a moment is normal; only start hunting after a real gap.
            if (SEARCH_ENABLED && lastFreshNs != 0 && (now - lastFreshNs) / 1e6 > SEARCH_DELAY_MS) {
                if (!searching) {
                    searching = true;
                    searchSwitchNs = now;
                    searchDir = 1;
                }
                if ((now - searchSwitchNs) / 1e6 > SEARCH_SWITCH_MS) {
                    searchDir = -searchDir;
                    searchSwitchNs = now;
                }
                out = slew(out, searchDir * SEARCH_POWER, dt);
                return guard(out);
            }
            // Brief gap between frames: hold the last command instead of dropping to zero.
            if (lastFreshNs != 0 && (now - lastFreshNs) / 1e6 <= MAX_HOLD_MS) return guard(out);
            out = slew(out, 0, dt);
            return guard(out);
        }

        lastFreshNs = now;
        searching = false;

        if (Math.abs(errDeg) <= DEADBAND_DEG) {
            lastErr = errDeg;
            deriv = 0;
            out = slew(out, 0, dt);
            return guard(out);
        }

        // Stall guard: pushing a stop never reduces the error, so stop wasting the servo.
        long nowMs = now / 1000000L;
        if (stallUntilNs != 0 && nowMs < stallUntilNs) {
            out = slew(out, 0, dt);
            return out;
        }
        if (Math.abs(errDeg) < Math.abs(bestErr) - STALL_IMPROVE_DEG || Math.signum(errDeg) != Math.signum(bestErr)) {
            bestErr = errDeg;
            lastImproveNs = now;
        } else if (lastImproveNs != 0 && (now - lastImproveNs) / 1e6 > STALL_MS) {
            // No progress for STALL_MS: assume the turret is against a stop.
            stallUntilNs = nowMs + (long) STALL_BACKOFF_MS;
            lastImproveNs = now;
            bestErr = errDeg;
            deriv = 0;
            out = slew(out, 0, dt);
            return out;
        }

        double rawDeriv = (errDeg - lastErr) / dt;
        deriv = DERIV_FILTER * deriv + (1 - DERIV_FILTER) * rawDeriv;
        lastErr = errDeg;

        double cmd = AIM_DIR * (KP * errDeg + KD * deriv);
        cmd = clamp(cmd, -MAX_POWER, MAX_POWER);
        if (Math.abs(cmd) > 1e-4 && Math.abs(cmd) < MIN_POWER) cmd = Math.signum(cmd) * MIN_POWER;
        out = slew(out, cmd, dt);
        return guard(out);
    }

    /** Public hook so a caller that drives the servo directly still updates the angle + guard. */
    public double applyGuard(double power) {
        return guard(power);
    }

    /** Applies the travel guard to a command and updates the dead-reckoned angle. */
    private double guard(double power) {
        long now = System.nanoTime();
        double dt = lastAngleNs == 0 ? 0 : Math.min((now - lastAngleNs) / 1e9, 0.2);
        lastAngleNs = now;

        if (!LIMITS_ENABLED) return power;

        // Positive power rotates the turret in the direction that raises the angle.
        double effective = Turret.INVERT ? -power : power;
        angleDeg += effective * DEG_PER_SEC * dt;

        if (angleDeg > LIMIT_DEG) {
            angleDeg = LIMIT_DEG;
            atLimit = effective > 0;
            if (effective > 0) return 0;
        } else if (angleDeg < -LIMIT_DEG) {
            angleDeg = -LIMIT_DEG;
            atLimit = effective < 0;
            if (effective < 0) return 0;
        } else {
            atLimit = false;
        }
        return power;
    }

    /** Manual override (dpad). Still goes through the slew and needs no camera. */
    public double manual(double direction) {
        long now = System.nanoTime();
        double dt = lastNs == 0 ? 0.02 : Math.min((now - lastNs) / 1e9, 0.1);
        lastNs = now;
        lastErr = 0;
        deriv = 0;
        out = slew(out, direction * MANUAL_POWER, dt);
        return guard(out);
    }

    /** Stop and forget the integrator/derivative state. */
    public double stop() {
        long now = System.nanoTime();
        double dt = lastNs == 0 ? 0.02 : Math.min((now - lastNs) / 1e9, 0.1);
        lastNs = now;
        lastErr = 0;
        deriv = 0;
        out = slew(out, 0, dt);
        return out;
    }

    private double slew(double current, double target, double dt) {
        double maxStep = SLEW_PER_SEC * dt;
        return current + clamp(target - current, -maxStep, maxStep);
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
