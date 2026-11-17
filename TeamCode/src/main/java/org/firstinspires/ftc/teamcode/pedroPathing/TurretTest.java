package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Turret wiring test. No camera, no follower — just move the two Axon servos.
 *
 *   dpad right / left = jog turret (position mode: 1 deg per loop, continuous: 25% power)
 *   right bumper      = 5x finer jog
 *   A                 = center (position) / stop (continuous)
 *   X (hold)          = sweep test: 1 s right, 1 s left, repeats
 *
 * The goal is to see BOTH servos move together, in the direction named, without fighting.
 * If one fights, flip Turret.MIRROR_B. If the whole turret turns the wrong way, that is fine —
 * LimelightAim has AIM_INVERT for that.
 */
@TeleOp(name = "Turret Test", group = "Vision")
public class TurretTest extends OpMode {

    private Turret turret;
    private double deg = 0;
    private long startNano;
    private String lastAction = "-";

    @Override
    public void init() {
        turret = Turret.find(hardwareMap);
        startNano = System.nanoTime();
        telemetry.addData("turret", turret == null ? "NOT FOUND in this config" : turret.describe());
        telemetry.addData("names tried", String.join(", ", Turret.NAMES));
        telemetry.update();
    }

    @Override
    public void loop() {
        if (turret == null) {
            telemetry.addData("turret", "NOT FOUND in this config");
            telemetry.addData("names tried", String.join(", ", Turret.NAMES));
            telemetry.update();
            return;
        }

        double dir = (gamepad1.dpad_right ? 1 : 0) - (gamepad1.dpad_left ? 1 : 0);
        double scale = gamepad1.right_bumper ? 0.2 : 1.0;
        boolean sweep = gamepad1.x;

        double powerCmd = 0;
        if (turret.isContinuous()) {
            if (sweep) {
                double t = (System.nanoTime() - startNano) / 1e9;
                powerCmd = Math.sin(t * Math.PI) > 0 ? 0.25 : -0.25;   // 1 s each way
                lastAction = "SWEEP " + (powerCmd > 0 ? "right" : "left");
            } else if (dir != 0) {
                powerCmd = dir * 0.25 * scale;
                lastAction = "JOG " + (dir > 0 ? "right" : "left");
            } else if (gamepad1.a) {
                powerCmd = 0;
                lastAction = "STOP";
            } else {
                lastAction = "idle";
            }
            turret.setPower(powerCmd);
        } else {
            if (sweep) {
                double t = (System.nanoTime() - startNano) / 1e9;
                deg = 30 * Math.sin(t * Math.PI);                        // +/-30 deg sweep
                lastAction = "SWEEP";
            } else {
                if (dir != 0) deg += dir * 1.0 * scale;
                if (gamepad1.a) deg = 0;
                deg = Math.max(TurretTest.MIN_DEG, Math.min(TurretTest.MAX_DEG, deg));
                lastAction = dir == 0 ? "hold" : "JOG " + (dir > 0 ? "right" : "left");
            }
            turret.setAngleDeg(deg);
        }

        telemetry.addData("turret", turret.describe());
        telemetry.addData("mode", turret.isContinuous() ? "continuous (power)" : "position (degrees)");
        telemetry.addData("action", lastAction);
        telemetry.addData("command", turret.isContinuous() ? powerCmd : deg);
        telemetry.addData("servo A out", turret.reported());
        telemetry.addData("servo B out", turret.reportedB());
        telemetry.addData("MIRROR_B", Turret.MIRROR_B);
        telemetry.update();
    }

    /** Position-mode soft limits, degrees. */
    public static double MIN_DEG = -90;
    public static double MAX_DEG = 90;

    @Override
    public void stop() {
        if (turret != null) turret.stop();
    }
}
