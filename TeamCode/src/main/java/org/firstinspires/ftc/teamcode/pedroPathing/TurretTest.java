package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Turret wiring test. No camera, no follower — just move the two servos.
 *
 *   dpad left / right = jog (position mode: 0.5 deg per loop, continuous: 25% power)
 *   A = go to center (position) or stop (continuous)
 *   right bumper = hold for slow jog (5x finer)
 *
 * Watch the turret and tell me: does it move, which way, and does it hit a stop?
 * If the second servo fights the first, flip Turret.MIRROR_B.
 */
@TeleOp(name = "Turret Test", group = "Vision")
public class TurretTest extends OpMode {

    private Turret turret;
    private double deg = 0;
    private double lastDir = 0;

    @Override
    public void init() {
        turret = Turret.find(hardwareMap);
        telemetry.addData("turret", turret == null ? "NOT FOUND in this config" : turret.describe());
        telemetry.addData("names tried", String.join(", ", Turret.NAMES));
        telemetry.update();
    }

    @Override
    public void loop() {
        if (turret == null) {
            telemetry.addData("turret", "NOT FOUND in this config");
            telemetry.update();
            return;
        }

        double dir = (gamepad1.dpad_right ? 1 : 0) - (gamepad1.dpad_left ? 1 : 0);
        double scale = gamepad1.right_bumper ? 0.2 : 1.0;
        lastDir = dir;

        if (turret.isContinuous()) {
            turret.setPower(dir * 0.25 * scale);
        } else {
            if (dir != 0) deg += dir * 0.5 * scale;
            if (gamepad1.a) deg = 0;
            deg = Math.max(-90, Math.min(90, deg));
            turret.setAngleDeg(deg);
        }

        telemetry.addData("turret", turret.describe());
        telemetry.addData("mode", turret.isContinuous() ? "continuous (power)" : "position (degrees)");
        telemetry.addData("command", turret.isContinuous() ? lastDir * 0.25 * scale : deg);
        telemetry.addData("reported", turret.reported());
        telemetry.addData("MIRROR_B", Turret.MIRROR_B);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (turret != null) turret.stop();
    }
}
