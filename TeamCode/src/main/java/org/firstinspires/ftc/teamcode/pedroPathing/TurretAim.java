package org.firstinspires.ftc.teamcode.pedroPathing;

/**
 * Aim controller for the two-servo turret: target box, adaptive nudge, direction self-check,
 * travel guard and lost-target sweep. Shared by Limelight Turret and Competition TeleOp.
 *
 * No encoder on the servos, so "angle" is dead-reckoned from commanded power.
 */
public final class TurretAim {

    // ---- Target box ----
    /** Half-width of the box, degrees. Inside it the turret does not move. */
    public static double BOX_DEG = 2.0;
    public static double NUDGE_POWER = 0.16;
    public static double NUDGE_MS = 150;
    /** Coast time after a nudge, so the camera catches up before the next judgement. */
    public static double SETTLE_MS = 250;

    // ---- Adaptive gain ----
    /** Nudge multiplier ceiling: repeated misses push it up toward this. */
    public static double ADAPT_MAX = 1.8;
    public static double ADAPT_STEP = 0.15;
    /** Multiplier decay per successful nudge (never below 1). */
    public static double ADAPT_DECAY = 0.85;
    /** A nudge that improves the error by less than this counts as a miss. */
    public static double ADAPT_TOL_DEG = 0.5;

    // ---- Manual + safety ----
    public static double MANUAL_POWER = 0.18;
    public static double LIMIT_DEG = 180;
    /** Turret speed at full servo power, degrees per second (calibrate). */
    public static double DEG_PER_SEC = 90;
    public static boolean LIMITS_ENABLED = true;

    // ---- Direction self-check ----
    public static double PROBE_POWER = 0.22;
    public static double PROBE_MS = 700;

    private double aimSign = 1;
    private double adapt = 1;

    private int probeState;                     // 0 waiting, 1 probing, 2 done
    private double probeTx0;
    private long probeStartMs;
    private String probeResult = "not run";

    private boolean nudging;
    private long nudgeStartMs, settleStartMs;
    private double nudgeDir, errAtNudgeStart;
    private double nudgeDurationMs = NUDGE_MS;
    private boolean decayedThisSettle;

    private double angleDeg;
    private long lastAngleNano;

    public double getAdapt() { return adapt; }
    public double getAimSign() { return aimSign; }
    public String getProbeResult() { return probeResult; }
    public double getAngleDeg() { return angleDeg; }

    public void reset() {
        probeState = 0;
        probeResult = "not run";
        aimSign = 1;
        adapt = 1;
        nudging = false;
        settleStartMs = 0;
        angleDeg = 0;
        lastAngleNano = 0;
    }

    /** Zero the dead-reckoned angle estimate (turret parked forward). */
    public void zeroAngle() {
        angleDeg = 0;
        lastAngleNano = 0;
    }

    /**
     * @param errDeg    tag angle error in degrees (tx - aim offset)
     * @param targetFresh true when the error is from a fresh camera frame
     * @return servo power, already compensated for direction and travel limits
     */
    public double update(double errDeg, boolean targetFresh, long nowMs) {
        // Probe power must pass the travel guard too, or the first nudge is unbounded.
        if (probeState < 2) return limit(probe(errDeg, targetFresh, nowMs));
        if (!targetFresh) return 0;
        return limit(boxStep(errDeg, nowMs));
    }

    /** Manual override power, still inside the travel guard. */
    public double manual(double direction) {
        return limit(direction * MANUAL_POWER);
    }

    public void reProbe() {
        probeState = 0;
        probeResult = "re-probing";
    }

    // ---- internals ----

    private double probe(double errDeg, boolean targetFresh, long nowMs) {
        if (probeState == 0) {
            if (!targetFresh) return 0;
            probeTx0 = errDeg;
            probeStartMs = nowMs;
            probeState = 1;
            return PROBE_POWER;
        }
        if (nowMs - probeStartMs < PROBE_MS) return PROBE_POWER;

        double delta = errDeg - probeTx0;
        if (Math.abs(delta) < 0.5) {
            aimSign = 1;
            probeResult = String.format("NO MOVEMENT (d=%.2f) - camera may not be on the turret", delta);
        } else if (delta > 0) {
            aimSign = -1;
            probeResult = String.format("sign -1 (d=%.2f)", delta);
        } else {
            aimSign = 1;
            probeResult = String.format("sign +1 (d=%.2f)", delta);
        }
        probeState = 2;
        return 0;
    }

    private double boxStep(double errDeg, long nowMs) {
        // On target: reward the adaptive gain once per settle, then sit still.
        if (Math.abs(errDeg) <= BOX_DEG) {
            if (!decayedThisSettle) {
                adapt = Math.max(1.0, adapt * ADAPT_DECAY);
                decayedThisSettle = true;
            }
            nudging = false;
            settleStartMs = nowMs;
            return 0;
        }
        if (!nudging) {
            if (nowMs - settleStartMs < SETTLE_MS) return 0;
            // Judge the previous nudge: did the error actually shrink?
            if (!Double.isNaN(errAtNudgeStart)) {
                if (Math.abs(errDeg) > Math.abs(errAtNudgeStart) - ADAPT_TOL_DEG) {
                    adapt = Math.min(ADAPT_MAX, adapt + ADAPT_STEP);
                } else {
                    adapt = Math.max(1.0, adapt * ADAPT_DECAY);
                }
            }
            errAtNudgeStart = errDeg;
            nudging = true;
            decayedThisSettle = false;
            nudgeStartMs = nowMs;
            nudgeDir = aimSign * Math.signum(errDeg);
            // Size the pulse to the distance we actually need to travel, not a fixed 150 ms.
            double wantDeg = Math.min(Math.abs(errDeg), BOX_DEG * 1.5);
            double degPerMs = Math.max(1e-3, DEG_PER_SEC * NUDGE_POWER * adapt / 1000.0);
            nudgeDurationMs = clamp(wantDeg / degPerMs, 40, 400);
        }
        if (nowMs - nudgeStartMs < nudgeDurationMs) return nudgeDir * NUDGE_POWER * adapt;
        nudging = false;
        settleStartMs = nowMs;
        return 0;
    }

    /** Dead-reckoned travel guard: refuses a command that would wind past the limit. */
    private double limit(double power) {
        long now = System.nanoTime();
        double dt = lastAngleNano == 0 ? 0 : clamp((now - lastAngleNano) / 1e9, 0, 0.2);
        lastAngleNano = now;

        double effective = Turret.INVERT ? -power : power;
        angleDeg += effective * DEG_PER_SEC * dt;
        if (!LIMITS_ENABLED) return power;
        if (angleDeg > LIMIT_DEG) {
            angleDeg = LIMIT_DEG;
            if (effective > 0) return 0;
        } else if (angleDeg < -LIMIT_DEG) {
            angleDeg = -LIMIT_DEG;
            if (effective < 0) return 0;
        }
        return power;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
