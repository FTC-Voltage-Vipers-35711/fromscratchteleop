package org.firstinspires.ftc.teamcode.pedroPathing;

import android.util.Log;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

/**
 * Turret wiring test. Nothing is commanded until you press something, so a start-up spin is
 * never this code.
 *
 *   dpad right / left = jog while held, stop on release
 *   right bumper      = half speed
 *   left bumper       = toggle "servos are actually continuous"  (0.5 = stop)
 *   X                 = cycle which servo is driven: both -> A -> B
 *   Y                 = toggle MIRROR_B
 *   B                 = toggle direction
 *
 * If the turret spins forever at start, SERVO_IS_CONTINUOUS is on, which is right for a
 * continuous-mode servo: 0.0 means full speed, 0.5 means stop. That is exactly why a position
 * command of 0.0 made it run away.
 */
@Disabled
@TeleOp(name = "Turret Test", group = "9 Diagnostics")
public class TurretTest extends OpMode {

    /** Jog rate for position-mode servos, degrees per second. */
    public static double JOG_DEG_PER_SEC = 30;
    /** Jog size for continuous-mode servos, 0..1 of full speed. */
    public static double JOG_POWER = 0.35;

    private Turret turret;
    private double deg;
    private boolean armed;              // no output until the first button press
    private double loopHz;
    private long lastLoopNano, lastLogMs;
    private String lastAction = "idle";
    private boolean jitter;             // avoid re-writing an identical stop command forever

    @Override
    public void init() {
        turret = Turret.find(hardwareMap);
        lastLoopNano = System.nanoTime();
        telemetry.addData("turret", turret == null ? "NOT FOUND in this config" : turret.describe());
        telemetry.addData("names tried", String.join(", ", Turret.NAMES));
        telemetry.update();
    }

    @Override
    public void loop() {
        long now = System.nanoTime();
        double dt = Math.min((now - lastLoopNano) / 1e9, 0.2);
        lastLoopNano = now;
        loopHz = dt > 0 ? 1.0 / dt : 0;

        if (turret == null) {
            telemetry.addData("turret", "NOT FOUND in this config");
            telemetry.update();
            return;
        }

        if (gamepad1.yWasPressed()) Turret.MIRROR_B = !Turret.MIRROR_B;
        if (gamepad1.bWasPressed()) Turret.INVERT = !Turret.INVERT;
        if (gamepad1.xWasPressed()) Turret.ONLY = (Turret.ONLY + 1) % 3;
        if (gamepad1.left_bumper) Turret.SERVO_IS_CONTINUOUS = !Turret.SERVO_IS_CONTINUOUS;

        double dir = (gamepad1.dpad_right ? 1 : 0) - (gamepad1.dpad_left ? 1 : 0);
        double scale = gamepad1.right_bumper ? 0.5 : 1.0;

        if (dir != 0) armed = true;

        if (turret.isContinuous()) {
            // Hardware configured as Continuous Rotation Servo: power control.
            double power = dir * JOG_POWER * scale;
            turret.setPower(power);
            lastAction = dir == 0 ? "stop" : (dir > 0 ? "jog right" : "jog left");
            telemetry.addData("command (power)", power);
        } else if (Turret.SERVO_IS_CONTINUOUS) {
            // Servo-configured, but programmed as continuous: 0.5 is stop.
            if (dir != 0) {
                turret.setPower(dir * JOG_POWER * scale);
                jitter = false;
                lastAction = dir > 0 ? "jog right" : "jog left";
            } else if (!jitter) {
                turret.setPower(0);      // one stop command, then leave it alone
                jitter = true;
                lastAction = "stop";
            }
            telemetry.addData("command (continuous)", dir * JOG_POWER * scale);
        } else {
            // Real position servos: slew-limited angle.
            if (dir != 0) {
                deg += dir * JOG_DEG_PER_SEC * scale * dt;
                lastAction = dir > 0 ? "jog right" : "jog left";
            } else if (gamepad1.a) {
                deg = 0;
                lastAction = "centre";
            } else {
                lastAction = "hold";
            }
            deg = Math.max(MIN_DEG, Math.min(MAX_DEG, deg));
            if (armed) turret.setAngleDeg(deg);
            telemetry.addData("target deg", deg);
            telemetry.addData("commanded deg", turret.commandedDeg());
        }

        telemetry.addData("turret", turret.describe());
        telemetry.addData("mode", turret.isContinuous() ? "CRServo"
                : Turret.SERVO_IS_CONTINUOUS ? "Servo as continuous" : "Servo position");
        telemetry.addData("action", lastAction);
        telemetry.addData("armed", armed);
        telemetry.addData("loop Hz", loopHz);
        telemetry.addData("servo A out", turret.reported());
        telemetry.addData("servo B out", turret.reportedB());
        telemetry.addData("driving", Turret.ONLY == 0 ? "both" : Turret.ONLY == 1 ? "A only" : "B only");
        telemetry.addData("MIRROR_B", Turret.MIRROR_B);
        telemetry.addData("INVERT", Turret.INVERT);
        telemetry.update();

        long nowMs = System.currentTimeMillis();
        if (nowMs - lastLogMs > 1000) {
            lastLogMs = nowMs;
            Log.i("TURRET_TELEM", String.format(
                    "hz=%.1f action=%s armed=%s cont=%s target=%.2f cmd=%.2f A=%.4f B=%.4f only=%d mirror=%s invert=%s",
                    loopHz, lastAction, armed, Turret.SERVO_IS_CONTINUOUS, deg, turret.commandedDeg(),
                    turret.reported(), turret.reportedB(), Turret.ONLY, Turret.MIRROR_B, Turret.INVERT));
        }
    }

    /** Position-mode soft limits, degrees. */
    public static double MIN_DEG = -90;
    public static double MAX_DEG = 90;

    @Override
    public void stop() {
        if (turret != null) turret.stop();
    }
}
