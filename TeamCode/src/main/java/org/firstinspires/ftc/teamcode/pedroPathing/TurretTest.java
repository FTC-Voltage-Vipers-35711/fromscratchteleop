package org.firstinspires.ftc.teamcode.pedroPathing;

import android.util.Log;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Turret wiring test. No camera, no follower — just move the two Axon servos.
 *
 *   dpad right / left = jog at JOG_DEG_PER_SEC (slow by design)
 *   right bumper      = half speed
 *   A                 = centre
 *   X                 = cycle which servo is driven: both -> A only -> B only
 *   Y                 = toggle MIRROR_B
 *   B                 = toggle direction (Turret.INVERT)
 *
 * Nothing is commanded in init/start, so any lurch at start is firmware, not this code.
 * Telemetry prints the loop rate: if the loop is fast but the servo still lags, the lag is
 * in the servo/rail (current draw), not the command path.
 */
@TeleOp(name = "Turret Test", group = "Vision")
public class TurretTest extends OpMode {

    /** Jog rate, degrees per second. Slow on purpose. */
    public static double JOG_DEG_PER_SEC = 15;

    private Turret turret;
    private double deg;
    private double loopHz;
    private long lastLoopNano;
    private String lastAction = "idle";
    private long lastLogMs;

    @Override
    public void init() {
        turret = Turret.find(hardwareMap);
        if (turret != null) {
            deg = (turret.reported() - Turret.SERVO_CENTER) * Turret.SERVO_DEG_PER_UNIT;
        }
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
            telemetry.addData("names tried", String.join(", ", Turret.NAMES));
            telemetry.update();
            return;
        }

        if (gamepad1.yWasPressed()) Turret.MIRROR_B = !Turret.MIRROR_B;
        if (gamepad1.bWasPressed()) Turret.INVERT = !Turret.INVERT;
        if (gamepad1.xWasPressed()) Turret.ONLY = (Turret.ONLY + 1) % 3;

        double dir = (gamepad1.dpad_right ? 1 : 0) - (gamepad1.dpad_left ? 1 : 0);
        double speed = JOG_DEG_PER_SEC * (gamepad1.right_bumper ? 0.5 : 1.0);

        if (turret.isContinuous()) {
            double power = dir * 0.15 * (gamepad1.right_bumper ? 0.5 : 1.0);
            turret.setPower(power);
            lastAction = dir == 0 ? "stop" : (dir > 0 ? "jog right" : "jog left");
            telemetry.addData("command (power)", power);
        } else {
            if (dir != 0) {
                deg += dir * speed * dt;
                lastAction = dir > 0 ? "jog right" : "jog left";
            } else if (gamepad1.a) {
                deg = 0;
                lastAction = "center";
            } else {
                lastAction = "hold";
            }
            deg = Math.max(MIN_DEG, Math.min(MAX_DEG, deg));
            turret.setAngleDeg(deg);
            telemetry.addData("target deg", deg);
            telemetry.addData("commanded deg", turret.commandedDeg());
        }

        telemetry.addData("turret", turret.describe());
        telemetry.addData("mode", turret.isContinuous() ? "continuous" : "position");
        telemetry.addData("action", lastAction);
        telemetry.addData("jog deg/s", speed);
        telemetry.addData("loop Hz", loopHz);
        telemetry.addData("servo A out", turret.reported());
        telemetry.addData("servo B out", turret.reportedB());
        telemetry.addData("driving", Turret.ONLY == 0 ? "both" : Turret.ONLY == 1 ? "A only" : "B only");
        telemetry.addData("MIRROR_B", Turret.MIRROR_B);
        telemetry.addData("INVERT", Turret.INVERT);
        telemetry.update();

        // 1 Hz line in logcat so the behaviour can be read back without the Driver Station.
        long nowMs = System.currentTimeMillis();
        if (nowMs - lastLogMs > 1000) {
            lastLogMs = nowMs;
            Log.i("TURRET_TELEM", String.format(
                    "hz=%.1f action=%s target=%.2f cmd=%.2f A=%.4f B=%.4f only=%d mirror=%s invert=%s",
                    loopHz, lastAction, deg, turret.commandedDeg(), turret.reported(), turret.reportedB(),
                    Turret.ONLY, Turret.MIRROR_B, Turret.INVERT));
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
