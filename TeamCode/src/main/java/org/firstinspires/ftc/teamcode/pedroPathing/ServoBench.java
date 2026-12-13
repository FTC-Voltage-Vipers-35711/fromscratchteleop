package org.firstinspires.ftc.teamcode.pedroPathing;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Flower Axon MAX Continuous Rotation (CR) bench (servo5, 0.50 = stop).
 *
 * Edits NewRobotTeleOp.FLOWER_UP_MS, FLOWER_DOWN_MS, FLOWER_CR_POWER, and SERVO_INVERT
 * directly so tuned values carry straight into New Robot TeleOp until the next robot restart.
 *
 *   dpad UP / DOWN    manual jog UP / DOWN at CR_POWER while held (measures hold duration in ms!)
 *   A                 run timed UP (FLOWER_UP_MS), then auto-stop at 0.50
 *   B                 run timed DOWN (FLOWER_DOWN_MS), then auto-stop at 0.50
 *   X                 STOP immediately (0.50)
 *   dpad LEFT/RIGHT   adjust active timer (UP or DOWN) by -/+50 ms
 *   LB / RB           save last manual jog duration into DOWN / UP timer
 *   Y                 flip direction (SERVO_INVERT)
 */
@Configurable
@Disabled
@TeleOp(name = "Servo Bench", group = "9 Diagnostics")
public class ServoBench extends OpMode {
    public static final String TAG = "SERVO";
    public static int STEP_MS = 50;

    private Servo servo;
    private int activeSlot = 1; // 1 = UP timer, 0 = DOWN timer
    private int timedDir = 0;   // +1 UP, -1 DOWN, 0 stop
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
            servo = hardwareMap.get(Servo.class, "servo5");
        } catch (Exception ignored) {
        }
        if (servo instanceof PwmControl) {
            try {
                ((PwmControl) servo).setPwmRange(new PwmControl.PwmRange(
                        NewRobotTeleOp.SERVO_PWM_LOW_US, NewRobotTeleOp.SERVO_PWM_HIGH_US));
            } catch (Exception ignored) {
            }
        }
        telemetry.addData("servo5", servo == null ? "NOT FOUND" : "OK  CR MODE  BUILD 25");
        telemetry.addData("timers", "UP=" + NewRobotTeleOp.FLOWER_UP_MS + " ms  DOWN=" + NewRobotTeleOp.FLOWER_DOWN_MS + " ms");
        telemetry.addLine("dpadU/D=jog(times hold)  A=testUP  B=testDN  X=STOP  L/R=+-50ms  RB/LB=saveHold  Y=inv");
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
            NewRobotTeleOp.SERVO_INVERT = !NewRobotTeleOp.SERVO_INVERT;
            android.util.Log.i(TAG, "servo5 invert=" + NewRobotTeleOp.SERVO_INVERT);
        }
        prevY = gamepad1.y;

        if (gamepad1.right_bumper && !prevRB && lastHoldMs > 0) {
            NewRobotTeleOp.FLOWER_UP_MS = (int) lastHoldMs;
            activeSlot = 1;
            android.util.Log.i(TAG, "servo5 saved UP_MS=" + NewRobotTeleOp.FLOWER_UP_MS);
        }
        if (gamepad1.left_bumper && !prevLB && lastHoldMs > 0) {
            NewRobotTeleOp.FLOWER_DOWN_MS = (int) lastHoldMs;
            activeSlot = 0;
            android.util.Log.i(TAG, "servo5 saved DOWN_MS=" + NewRobotTeleOp.FLOWER_DOWN_MS);
        }
        prevRB = gamepad1.right_bumper;
        prevLB = gamepad1.left_bumper;

        if (gamepad1.dpad_left || gamepad1.dpad_right) {
            if (now - lastStepMs > 120) {
                lastStepMs = now;
                int d = gamepad1.dpad_right ? STEP_MS : -STEP_MS;
                if (activeSlot == 1) {
                    NewRobotTeleOp.FLOWER_UP_MS = Math.max(50, NewRobotTeleOp.FLOWER_UP_MS + d);
                } else {
                    NewRobotTeleOp.FLOWER_DOWN_MS = Math.max(50, NewRobotTeleOp.FLOWER_DOWN_MS + d);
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
            power = dir * NewRobotTeleOp.FLOWER_CR_POWER;
        } else {
            if (jogging) {
                lastHoldMs = now - jogStartMs;
                jogging = false;
                android.util.Log.i(TAG, "servo5 jog " + (jogDir == 1 ? "UP" : "DOWN")
                        + " held=" + lastHoldMs + " ms");
            }
            if (gamepad1.a && !prevA) {
                activeSlot = 1;
                timedDir = 1;
                stopAtMs = now + NewRobotTeleOp.FLOWER_UP_MS;
                android.util.Log.i(TAG, "servo5 timed UP " + NewRobotTeleOp.FLOWER_UP_MS + " ms");
            } else if (gamepad1.b && !prevB) {
                activeSlot = 0;
                timedDir = -1;
                stopAtMs = now + NewRobotTeleOp.FLOWER_DOWN_MS;
                android.util.Log.i(TAG, "servo5 timed DOWN " + NewRobotTeleOp.FLOWER_DOWN_MS + " ms");
            }
            if (timedDir != 0 && now < stopAtMs) {
                power = timedDir * NewRobotTeleOp.FLOWER_CR_POWER;
            } else {
                timedDir = 0;
                power = 0;
            }
        }
        prevA = gamepad1.a;
        prevB = gamepad1.b;

        double signed = NewRobotTeleOp.SERVO_INVERT ? -power : power;
        double cmd = clamp(0.5 + 0.5 * signed, 0, 1);
        if (servo != null && (Double.isNaN(lastSent) || Math.abs(cmd - lastSent) > 1e-4)) {
            servo.setPosition(cmd);
            lastSent = cmd;
        }

        telemetry.addData("servo5", servo == null ? "*** NOT IN CONFIG ***" : "CR MODE  BUILD 25");
        telemetry.addData("state", jogging ? (jogDir == 1 ? "JOG UP " : "JOG DOWN ") + lastHoldMs + " ms"
                : timedDir == 1 ? "TIMED UP (" + (stopAtMs - now) + " ms left)"
                : timedDir == -1 ? "TIMED DOWN (" + (stopAtMs - now) + " ms left)"
                : "STOPPED (0.50)");
        telemetry.addData("cmd / pwr", fmt(cmd) + "  pwr=" + fmt(power)
                + (NewRobotTeleOp.SERVO_INVERT ? "  INV" : ""));
        telemetry.addData("timers", (activeSlot == 1 ? "*" : " ") + "UP=" + NewRobotTeleOp.FLOWER_UP_MS + " ms   "
                + (activeSlot == 0 ? "*" : " ") + "DOWN=" + NewRobotTeleOp.FLOWER_DOWN_MS + " ms");
        telemetry.addData("last jog hold", lastHoldMs + " ms  (RB=save to UP, LB=save to DOWN)");
        telemetry.addData("keys", "U/D=jog  A=UP  B=DOWN  X=stop  L/R=+-50ms  Y=inv");
    }

    @Override
    public void stop() {
        if (servo != null) servo.setPosition(0.5);
    }

    private double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    private String fmt(double v) {
        return String.format("%.2f", v);
    }
}
