package org.firstinspires.ftc.teamcode.pedroPathing;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;

/**
 * Continuous Rotation bench for the pollen blocker (Control Hub port 2, CRServo "blocker").
 *
 * Starts STOPPED (0.0). Edits NewRobotTeleOp.BLOCKER_OPEN_MS, BLOCKER_CLOSE_MS,
 * BLOCKER_POWER, and BLOCKER_INVERT directly so tuned values carry straight into
 * New Robot TeleOp until the next robot restart.
 *
 *   dpad UP / DOWN    manual jog OPEN / CLOSE while held (measures hold duration in ms!)
 *   A                 test timed OPEN (BLOCKER_OPEN_MS), then stop
 *   B                 test timed CLOSE (BLOCKER_CLOSE_MS), then stop
 *   X                 STOP immediately (0.0)
 *   dpad LEFT/RIGHT   adjust active timer by -/+25 ms
 *   RB / LB           save last manual jog hold into OPEN / CLOSE timer
 *   Y                 flip direction (BLOCKER_INVERT)
 */
@Configurable
@TeleOp(name = "Blocker Bench", group = "9 Diagnostics")
public class BlockerBench extends OpMode {
    public static final String TAG = "BLOCKER";
    public static int STEP_MS = 25;

    private CRServo blocker;
    private int activeSlot = 1; // 1 = OPEN, 0 = CLOSE
    private int timedDir = 0;   // +1 OPEN, -1 CLOSE, 0 stop
    private long stopAtMs = 0;

    private boolean jogging = false;
    private int jogDir = 0;
    private long jogStartMs = 0;
    private long lastHoldMs = 0;

    private boolean prevA = false, prevB = false, prevY = false, prevLB = false, prevRB = false;
    private long lastStepMs = 0;
    private double lastSent = Double.NaN;

    @Override
    public void init() {
        try {
            blocker = hardwareMap.get(CRServo.class, "blocker");
        } catch (Exception ignored) {
        }
        telemetry.addData("blocker", blocker == null ? "NOT FOUND (CH port 2 CRServo)" : "OK  CR MODE  BUILD 26");
        telemetry.addData("all CRServos", hardwareMap.getAllNames(CRServo.class));
        telemetry.addData("timers", "OPEN=" + NewRobotTeleOp.BLOCKER_OPEN_MS
                + " ms  CLOSE=" + NewRobotTeleOp.BLOCKER_CLOSE_MS + " ms");
        telemetry.addLine("U/D=jog(times)  A=OPEN  B=CLOSE  X=STOP  L/R=+-25ms  RB/LB=saveHold  Y=inv");
        telemetry.update();
    }

    @Override
    public void loop() {
        long now = System.currentTimeMillis();

        if (gamepad1.x) {
            timedDir = 0;
            stopAtMs = 0;
            jogging = false;
        }

        if (gamepad1.y && !prevY) {
            NewRobotTeleOp.BLOCKER_INVERT = !NewRobotTeleOp.BLOCKER_INVERT;
            android.util.Log.i(TAG, "blocker invert=" + NewRobotTeleOp.BLOCKER_INVERT);
        }
        prevY = gamepad1.y;

        if (gamepad1.right_bumper && !prevRB && lastHoldMs > 0) {
            NewRobotTeleOp.BLOCKER_OPEN_MS = (int) lastHoldMs;
            activeSlot = 1;
            android.util.Log.i(TAG, "blocker saved OPEN_MS=" + NewRobotTeleOp.BLOCKER_OPEN_MS);
        }
        if (gamepad1.left_bumper && !prevLB && lastHoldMs > 0) {
            NewRobotTeleOp.BLOCKER_CLOSE_MS = (int) lastHoldMs;
            activeSlot = 0;
            android.util.Log.i(TAG, "blocker saved CLOSE_MS=" + NewRobotTeleOp.BLOCKER_CLOSE_MS);
        }
        prevRB = gamepad1.right_bumper;
        prevLB = gamepad1.left_bumper;

        if (gamepad1.dpad_left || gamepad1.dpad_right) {
            if (now - lastStepMs > 120) {
                lastStepMs = now;
                int d = gamepad1.dpad_right ? STEP_MS : -STEP_MS;
                if (activeSlot == 1) {
                    NewRobotTeleOp.BLOCKER_OPEN_MS = Math.max(25, NewRobotTeleOp.BLOCKER_OPEN_MS + d);
                } else {
                    NewRobotTeleOp.BLOCKER_CLOSE_MS = Math.max(25, NewRobotTeleOp.BLOCKER_CLOSE_MS + d);
                }
            }
        }

        double power = 0;
        if (gamepad1.dpad_up || gamepad1.dpad_down) {
            timedDir = 0;
            int dir = gamepad1.dpad_up ? 1 : -1;
            if (!jogging || dir != jogDir) {
                jogging = true;
                jogDir = dir;
                jogStartMs = now;
            }
            lastHoldMs = now - jogStartMs;
            activeSlot = dir == 1 ? 1 : 0;
            power = dir * NewRobotTeleOp.BLOCKER_POWER;
        } else {
            if (jogging) {
                lastHoldMs = now - jogStartMs;
                jogging = false;
                android.util.Log.i(TAG, "blocker jog " + (jogDir == 1 ? "OPEN" : "CLOSE")
                        + " held=" + lastHoldMs + " ms");
            }
            if (gamepad1.a && !prevA) {
                activeSlot = 1;
                timedDir = 1;
                stopAtMs = now + NewRobotTeleOp.BLOCKER_OPEN_MS;
                android.util.Log.i(TAG, "blocker timed OPEN " + NewRobotTeleOp.BLOCKER_OPEN_MS + " ms");
            } else if (gamepad1.b && !prevB) {
                activeSlot = 0;
                timedDir = -1;
                stopAtMs = now + NewRobotTeleOp.BLOCKER_CLOSE_MS;
                android.util.Log.i(TAG, "blocker timed CLOSE " + NewRobotTeleOp.BLOCKER_CLOSE_MS + " ms");
            }
            if (timedDir != 0 && now < stopAtMs) {
                power = timedDir * NewRobotTeleOp.BLOCKER_POWER;
            } else {
                timedDir = 0;
                power = 0;
            }
        }
        prevA = gamepad1.a;
        prevB = gamepad1.b;

        double signed = clamp(NewRobotTeleOp.BLOCKER_INVERT ? -power : power, -1.0, 1.0);
        if (blocker != null && (Double.isNaN(lastSent) || Math.abs(signed - lastSent) > 1e-4)) {
            blocker.setPower(signed);
            lastSent = signed;
        }

        telemetry.addData("blocker", blocker == null ? "*** NOT IN CONFIG ***" : "CR MODE  BUILD 26");
        telemetry.addData("state", jogging ? (jogDir == 1 ? "JOG OPEN " : "JOG CLOSE ") + lastHoldMs + " ms"
                : timedDir == 1 ? "TIMED OPEN (" + (stopAtMs - now) + " ms left)"
                : timedDir == -1 ? "TIMED CLOSE (" + (stopAtMs - now) + " ms left)"
                : "STOPPED (0.00)");
        telemetry.addData("power", fmt(signed) + (NewRobotTeleOp.BLOCKER_INVERT ? "  INV" : ""));
        telemetry.addData("timers", (activeSlot == 1 ? "*" : " ") + "OPEN=" + NewRobotTeleOp.BLOCKER_OPEN_MS + " ms   "
                + (activeSlot == 0 ? "*" : " ") + "CLOSE=" + NewRobotTeleOp.BLOCKER_CLOSE_MS + " ms");
        telemetry.addData("last jog hold", lastHoldMs + " ms  (RB=save OPEN, LB=save CLOSE)");
        telemetry.addData("keys", "U/D=jog  A=OPEN  B=CLOSE  X=stop  L/R=+-25ms  Y=inv");
    }

    @Override
    public void stop() {
        if (blocker != null) blocker.setPower(0);
    }

    private double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    private String fmt(double v) {
        return String.format("%.2f", v);
    }
}
