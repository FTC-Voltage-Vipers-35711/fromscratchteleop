package org.firstinspires.ftc.teamcode.pedroPathing;

import android.util.Log;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.List;

/**
 * Limelight Turret — turret-only aim test, no drivetrain, no shooter.
 *
 * The Limelight connects straight to the Control Hub over USB, so this needs nothing but the
 * camera and the two turret servos. It finds the biggest AprilTag in view (or TARGET_TAG_ID if
 * you set one), and drives the turret until that tag sits on the aim point.
 *
 *   A = toggle auto-aim
 *   dpad left / right = manual override
 *   Y = flip turret direction (Turret.INVERT)
 *
 * Telemetry shows every tag id in view, so you can read off the hive's tag and then lock
 * TARGET_TAG_ID to it.
 */
@Configurable
@TeleOp(name = "Limelight Turret", group = "Vision")
public class LimelightTurret extends OpMode {

    public static String LIMELIGHT_NAME = "limelight";
    public static int PIPELINE = 1;                 // pipe_fiducial
    /** Blue hive tags. Aim between them so the turret sits on the goal centre. */
    public static int[] BLUE_HIVE_TAGS = {38, 39};   // verified on the robot 2026-11-18
    /** Red hive tags, unused while ALLIANCE is BLUE. */
    public static int[] RED_HIVE_TAGS = {};
    public enum Alliance { BLUE, RED }
    public static Alliance ALLIANCE = Alliance.BLUE;
    public static int[] HIVE_TAGS = BLUE_HIVE_TAGS;
    /** true = use the midpoint of the hive tags; false = single tag (TARGET_TAG_ID or biggest). */
    public static boolean AIM_BETWEEN_HIVE_TAGS = true;
    public static int TARGET_TAG_ID = 0;            // used only when AIM_BETWEEN_HIVE_TAGS = false
    /** Poll below the camera frame rate; polling faster made the driver return null for seconds. */
    public static int POLL_HZ = 20;
    public static double MAX_STALE_MS = 400;

    /** Camera-to-barrel angle: aim until tx equals this. 0 = camera parallel to the barrel. */
    public static double AIM_OFFSET_DEG = 0;

    public enum AimMode { BOX, PID }
    /** BOX = nudge into a small target box; PID = continuous closed loop. */
    public static AimMode AIM_MODE = AimMode.BOX;
    /** Half-width of the target box, degrees. Anything inside it is "on target". */
    public static double BOX_DEG = 2.0;
    /** Nudge strength and duration for BOX mode. */
    public static double NUDGE_POWER = 0.16;
    public static double NUDGE_MS = 150;
    /** Wait this long after a nudge before judging the error again (camera latency). */
    public static double SETTLE_MS = 250;
    /** Keep using a hive tag's last angle this long after it leaves the frame. */
    public static double TAG_MEMORY_MS = 250;
    /** Repeated misses push the nudge power up to this multiple. */
    public static double ADAPT_MAX = 2.5;
    public static double ADAPT_STEP = 0.15;

    // ---- Aim PID (camera is on the turret, so this is a moving-target loop) ----
    public static double KP = 0.020;
    public static double KI = 0.0008;
    public static double KD = 0.0045;
    public static double AIM_MAX_POWER = 0.30;
    /** Continuous servos stall below this, so any non-zero command gets at least this much. */
    public static double AIM_MIN_POWER = 0.04;
    /** Stop inside DEADBAND, do not resume until outside RESUME (stops the hunting). */
    public static double AIM_DEADBAND_DEG = 1.2;
    public static double AIM_RESUME_DEG = 2.5;
    /** Output smoothing: max change of servo power per second. */
    public static double POWER_SLEW_PER_SEC = 1.5;
    /** Derivative low-pass weight on the previous value (0.7 = smooth, 0 = raw). */
    public static double DERIV_FILTER = 0.7;
    /** Keep driving on the last good frame this long instead of dropping to zero. */
    public static double STALE_HOLD_MS = 400;
    public static double MANUAL_POWER = 0.18;

    // ---- Direction self-calibration ----
    /**
     * Nudges the turret, watches which way tx moves, and derives the sign the aim loop needs.
     * If tx does not move at all, the camera is not on the turret and no sign can help.
     */
    public static boolean AUTO_SIGN = true;
    public static double PROBE_POWER = 0.22;
    public static double PROBE_MS = 700;

    // ---- Search sweep when no tag is visible ----
    public static boolean SEARCH_WHEN_LOST = true;
    public static double SEARCH_POWER = 0.12;
    public static double SEARCH_SWEEP_MS = 1500;
    public static double SEARCH_DELAY_MS = 600;

    // ---- Turret travel guard ----
    /**
     * Continuous servos have no position feedback, so travel is dead-reckoned from commanded
     * power. Set DEG_PER_SEC to the turret's measured speed at full servo power.
     */
    public static double TURRET_DEG_PER_SEC = 90;
    public static double TURRET_LIMIT_DEG = 180;
    /** X button re-zeros the dead-reckoned angle (park the turret facing forward first). */
    public static boolean LIMITS_ENABLED = true;

    private Limelight3A limelight;
    private Turret turret;

    private boolean autoAim = true;
    private double lastTurretPower = Double.NaN;
    private long lastLogMs;

    // PID state
    private double lastErr, deriv, integral, cmdPower;
    private long lastPidNano;
    private boolean settled;

    /** Dead-reckoned turret angle, degrees from where X was last pressed. */
    private double turretAngleDeg;
    private long lastAngleNano;

    // Search state
    private double searchDir = 1;
    private long sweepStartMs;
    private long lastFrameMs;

    // BOX mode pulse state
    private boolean nudging;
    private long nudgeStartMs, settleStartMs;
    private double nudgeDir;
    private double adapt = 1, errAtNudge;

    // Per-hive-tag memory so the midpoint does not jump when a tag leaves the frame
    private final double[] hiveTxMem = {Double.NaN, Double.NaN};
    private final long[] hiveStamp = {0, 0};

    /** Tag we are locked onto, so tiny area differences cannot steal the target. */
    private int lockedTagId = -1;
    private long lockedSeenMs;

    // Sign calibration
    private int aimSign = 1;
    private int probeState;           // 0 = waiting for a tag, 1 = probing, 2 = done
    private double probeTx0;
    private long probeStartMs;
    private String probeResult = "not run";

    // last target
    private boolean haveTag;
    private int tagId = -1;
    private double tx, ty, ta;
    private long lastSeenMs;
    private String tagList = "-";

    @Override
    public void init() {
        HIVE_TAGS = ALLIANCE == Alliance.RED ? RED_HIVE_TAGS : BLUE_HIVE_TAGS;
        try {
            limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
            limelight.pipelineSwitch(PIPELINE);
            limelight.setPollRateHz(POLL_HZ);  // must be before start()
            limelight.start();
        } catch (Exception e) {
            limelight = null;
        }

        // Turret flags are static; reset them so a previous OpMode cannot change this run.
        Turret.SERVO_IS_CONTINUOUS = true;
        Turret.MIRROR_B = false;
        Turret.INVERT = false;
        Turret.ONLY = 0;

        turret = Turret.find(hardwareMap);

        telemetry.addData("limelight", limelight == null ? "NOT in config" : "started");
        telemetry.addData("turret", turret == null ? "NOT FOUND" : turret.describe());
        telemetry.addData("pipeline", PIPELINE);
        telemetry.update();
    }

    @Override
    public void loop() {
        if (gamepad1.aWasPressed()) autoAim = !autoAim;
        if (gamepad1.bWasPressed()) { probeState = 0; probeResult = "re-probing"; }
        if (gamepad1.yWasPressed()) Turret.INVERT = !Turret.INVERT;

        readTarget();

        boolean reachable = limelight != null && limelight.isConnected();
        boolean fresh = haveTag && (System.currentTimeMillis() - lastSeenMs) < MAX_STALE_MS;

        double aimError = tx - AIM_OFFSET_DEG;
        double turretPower = 0;

        if (turret != null && AUTO_SIGN) runSignProbe(fresh);
        boolean probing = AUTO_SIGN && probeState < 2;   // probe owns the servos; do not fight it

        if (turret != null && !probing) {
            if (gamepad1.dpad_left) {
                turretPower = -MANUAL_POWER;
                resetPid();
            } else if (gamepad1.dpad_right) {
                turretPower = MANUAL_POWER;
                resetPid();
            } else if (autoAim && haveTag && (System.currentTimeMillis() - lastSeenMs) < STALE_HOLD_MS) {
                turretPower = AIM_MODE == AimMode.BOX
                        ? boxStep(aimError, System.currentTimeMillis())
                        : aimSign * pidStep(aimError);
            } else if (autoAim && SEARCH_WHEN_LOST
                    && (System.currentTimeMillis() - lastFrameMs) > SEARCH_DELAY_MS) {
                // Nothing in view: sweep slowly left/right until a tag shows up.
                if (System.currentTimeMillis() - sweepStartMs > SEARCH_SWEEP_MS) {
                    searchDir = -searchDir;
                    sweepStartMs = System.currentTimeMillis();
                }
                resetPid();
                turretPower = searchDir * SEARCH_POWER;
            } else {
                resetPid();
                turretPower = 0;
            }
            double limited = applyTravelLimit(turretPower, gamepad1.xWasPressed());
            if (limited == 0 && turretPower != 0 && SEARCH_WHEN_LOST) {
                // Hit a travel limit while searching: come back the other way.
                searchDir = -searchDir;
                sweepStartMs = System.currentTimeMillis();
            }
            turretPower = limited;
            if (turretPower != lastTurretPower) {
                lastTurretPower = turretPower;
                turret.setPower(turretPower);
            }
        }

        telemetry.addLine("---- CAMERA ----");
        telemetry.addData("limelight", limelight == null ? "NOT in config"
                : reachable ? "ok, " + limelight.getTimeSinceLastUpdate() + " ms old"
                : "UNREACHABLE (no usb link)");
        telemetry.addLine("---- TARGET ----");
        telemetry.addData("tag id", haveTag ? tagId : -1);
        telemetry.addData("tags in view", tagList);
        telemetry.addData("tx deg", tx);
        telemetry.addData("ty deg", ty);
        telemetry.addData("ta %", ta * 100);
        telemetry.addData("age ms", haveTag ? System.currentTimeMillis() - lastSeenMs : -1);
        telemetry.addLine("---- TURRET ----");
        telemetry.addData("auto aim", autoAim);
        telemetry.addData("aim error deg", aimError);
        telemetry.addData("d(err)/dt", deriv);
        telemetry.addData("settled", settled);
        telemetry.addData("mode", AIM_MODE + " box=" + BOX_DEG + " deg");
        telemetry.addData("adaptive gain", adapt);
        telemetry.addData("power", turretPower);
        telemetry.addData("locked tag", lockedTagId);
        telemetry.addData("hive tags", java.util.Arrays.toString(HIVE_TAGS));
        telemetry.addData("alliance", ALLIANCE);
        telemetry.addData("aim sign", aimSign);
        telemetry.addData("sign probe", probeResult);
        telemetry.addData("turret angle est", turretAngleDeg);
        telemetry.addData("limit +/- deg", TURRET_LIMIT_DEG);
        telemetry.addData("turret", turret == null ? "NOT FOUND" : turret.describe());
        telemetry.addData("servo A / B", turret == null ? "-"
                : String.format("%.3f / %.3f", turret.reported(), turret.reportedB()));
        telemetry.addData("INVERT (Y)", Turret.INVERT);
        telemetry.update();

        long now = System.currentTimeMillis();
        if (now - lastLogMs > 1000) {
            lastLogMs = now;
            Log.i("LLTURRET_TELEM", String.format(
                    "ll=%s tag=%d tags=%s tx=%.1f err=%.1f d=%.1f power=%.2f settled=%s fresh=%s aim=%s sign=%d probe=[%s] search=%.0f",
                    limelight == null ? "noconfig" : reachable ? "ok" : "unreachable",
                    haveTag ? tagId : -1, tagList, tx, aimError, deriv, turretPower, settled, fresh,
                    autoAim, aimSign, probeResult, searchDir));
        }
    }

    /**
     * Pushes +PROBE_POWER for PROBE_MS and compares tx before/after.
     * tx increasing means +power turns the camera away from the tag, so the loop needs -1.
     */
    private void runSignProbe(boolean fresh) {
        long now = System.currentTimeMillis();
        if (probeState == 2) return;
        if (probeState == 0) {
            if (!fresh) { turret.setPower(0); return; }      // wait until a tag is visible
            probeTx0 = tx;
            probeStartMs = now;
            probeState = 1;
            turret.setPower(PROBE_POWER);
            return;
        }
        // probing
        if (now - probeStartMs < PROBE_MS) {
            turret.setPower(PROBE_POWER);
            return;
        }
        turret.setPower(0);
        double delta = tx - probeTx0;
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
        resetPid();
    }

    /**
     * Keeps the turret inside +/- TURRET_LIMIT_DEG by dead reckoning. A command that would push
     * past the limit is dropped, so the turret cannot wind itself around the robot.
     */
    private double applyTravelLimit(double power, boolean zeroNow) {
        long now = System.nanoTime();
        double dt = lastAngleNano == 0 ? 0 : clamp((now - lastAngleNano) / 1e9, 0, 0.2);
        lastAngleNano = now;

        if (zeroNow) turretAngleDeg = 0;

        double effective = Turret.INVERT ? -power : power;
        turretAngleDeg += effective * TURRET_DEG_PER_SEC * dt;

        if (!LIMITS_ENABLED) return power;
        if (turretAngleDeg > TURRET_LIMIT_DEG) {
            turretAngleDeg = TURRET_LIMIT_DEG;
            if (effective > 0) return 0;
        } else if (turretAngleDeg < -TURRET_LIMIT_DEG) {
            turretAngleDeg = -TURRET_LIMIT_DEG;
            if (effective < 0) return 0;
        }
        return power;
    }

    /**
     * BOX mode: if the error is outside the box, pulse the turret for NUDGE_MS toward the
     * target, then coast for SETTLE_MS so the camera can catch up before judging again.
     */
    private double boxStep(double err, long now) {
        if (Math.abs(err) <= BOX_DEG) {
            nudging = false;
            settleStartMs = now;
            return 0;
        }
        if (!nudging) {
            if (now - settleStartMs < SETTLE_MS) return 0;   // still coasting
            // Adaptive: if the last nudge did not shrink the error, push harder next time.
            if (!Double.isNaN(errAtNudge)) {
                if (Math.abs(err) > Math.abs(errAtNudge) - 0.5) adapt = Math.min(ADAPT_MAX, adapt + ADAPT_STEP);
                else adapt = Math.max(1.0, adapt * 0.85);
            }
            errAtNudge = err;
            nudging = true;
            nudgeStartMs = now;
            nudgeDir = aimSign * Math.signum(err);
        }
        if (now - nudgeStartMs < NUDGE_MS) return nudgeDir * NUDGE_POWER * adapt;
        nudging = false;
        settleStartMs = now;
        return 0;
    }

    /** PD with filtered derivative, integral clamp, deadband hysteresis and output slew. */
    private double pidStep(double err) {
        long now = System.nanoTime();
        double dt = lastPidNano == 0 ? 0.02 : clamp((now - lastPidNano) / 1e9, 1e-3, 0.2);
        lastPidNano = now;

        double rawDeriv = (err - lastErr) / dt;
        deriv = DERIV_FILTER * deriv + (1 - DERIV_FILTER) * rawDeriv;
        lastErr = err;

        // Deadband with hysteresis: settle once, then stay settled until the error grows.
        if (Math.abs(err) < AIM_DEADBAND_DEG) settled = true;
        else if (Math.abs(err) > AIM_RESUME_DEG) settled = false;

        double out;
        if (settled) {
            integral = 0;
            out = 0;
        } else {
            integral = clamp(integral + err * dt, -200, 200);
            out = KP * err + KI * integral - KD * deriv;
            out = clamp(out, -AIM_MAX_POWER, AIM_MAX_POWER);
            // A continuous servo will not move below its stall power; snap to the minimum.
            if (Math.abs(out) > 1e-4 && Math.abs(out) < AIM_MIN_POWER) {
                out = Math.copySign(AIM_MIN_POWER, out);
            }
        }

        double maxStep = POWER_SLEW_PER_SEC * dt;
        cmdPower += clamp(out - cmdPower, -maxStep, maxStep);
        return cmdPower;
    }

    private void resetPid() {
        lastPidNano = 0;
        deriv = 0;
        integral = 0;
        lastErr = 0;
        cmdPower = 0;
        settled = false;
    }

    /** Picks the target tag and refreshes tx/ty/ta plus the list of visible ids. */
    private void readTarget() {
        if (limelight == null) return;
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) return;
        lastFrameMs = System.currentTimeMillis();

        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (tags == null || tags.isEmpty()) {
            tagList = "none";
            return;
        }

        StringBuilder ids = new StringBuilder();
        LLResultTypes.FiducialResult best = null;
        LLResultTypes.FiducialResult locked = null;
        LLResultTypes.FiducialResult biggest = null;
        int hiveSeen = 0;
        double hiveTxSum = 0, hiveTySum = 0, hiveTaMax = 0;

        for (LLResultTypes.FiducialResult t : tags) {
            if (ids.length() > 0) ids.append(',');
            ids.append(t.getFiducialId());

            if (isHiveTag(t.getFiducialId())) {
                hiveSeen++;
                hiveTxSum += t.getTargetXDegrees();
                hiveTySum += t.getTargetYDegrees();
                hiveTaMax = Math.max(hiveTaMax, t.getTargetArea());
            }

            if (TARGET_TAG_ID != 0 && t.getFiducialId() != TARGET_TAG_ID) continue;
            if (biggest == null || t.getTargetArea() > biggest.getTargetArea()) biggest = t;
            if (t.getFiducialId() == lockedTagId) locked = t;
        }
        tagList = ids.toString();

        if (AIM_BETWEEN_HIVE_TAGS) {
            long nowMs = System.currentTimeMillis();
            // Remember each hive tag's angle, so losing one for a frame does not move the target.
            for (LLResultTypes.FiducialResult t : tags) {
                int idx = hiveIndex(t.getFiducialId());
                if (idx >= 0) {
                    hiveTxMem[idx] = t.getTargetXDegrees();
                    hiveStamp[idx] = nowMs;
                }
            }
            double sum = 0;
            int n = 0;
            for (int i = 0; i < hiveTxMem.length; i++) {
                if (!Double.isNaN(hiveTxMem[i]) && nowMs - hiveStamp[i] < TAG_MEMORY_MS) {
                    sum += hiveTxMem[i];
                    n++;
                }
            }
            if (n > 0) {
                tx = sum / n;
                ty = 0;
                ta = hiveTaMax;
                tagId = -n;                       // negative = midpoint marker
                lastSeenMs = nowMs;
                haveTag = true;
                return;
            }
        }

        // Single-tag mode: stick with the tag we already aim at while it is visible.
        best = locked != null ? locked : biggest;
        if (best != null && best.getFiducialId() != lockedTagId) {
            lockedTagId = best.getFiducialId();
            resetPid();
        }
        lockedSeenMs = System.currentTimeMillis();

        if (best == null) return;
        tx = best.getTargetXDegrees();
        ty = best.getTargetYDegrees();
        ta = best.getTargetArea();
        tagId = best.getFiducialId();
        lastSeenMs = System.currentTimeMillis();
        haveTag = true;
    }

    private int hiveIndex(int id) {
        if (HIVE_TAGS == null) return -1;
        for (int i = 0; i < HIVE_TAGS.length && i < hiveTxMem.length; i++) {
            if (HIVE_TAGS[i] == id) return i;
        }
        return -1;
    }

    private boolean isHiveTag(int id) {
        if (HIVE_TAGS == null) return false;
        for (int t : HIVE_TAGS) if (t == id) return true;
        return false;
    }

    private int firstHiveTagSeen(List<LLResultTypes.FiducialResult> tags) {
        for (LLResultTypes.FiducialResult t : tags) if (isHiveTag(t.getFiducialId())) return t.getFiducialId();
        return -1;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    @Override
    public void stop() {
        if (turret != null) turret.stop();
        if (limelight != null) limelight.stop();
    }
}
