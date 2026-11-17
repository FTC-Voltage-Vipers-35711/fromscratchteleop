package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Turret wiring test. No camera, no follower — just move the two Axon servos.
 *
 *   dpad right / left = jog turret (position mode: 2 deg per loop, continuous: 25% power)
 *   right bumper      = 5x finer jog
 *   A                 = go to the centre value (0.5)
 *   X (hold)          = sweep test: 1 s right, 1 s left, repeats
 *   Y                 = toggle mirroring between the two servos (try both if the turret binds)
 *
 * The turret is NOT moved on start: it holds whatever position the servos powered up in, so a
 * start-up lurch means firmware, not this code.
 */
@TeleOp(name = "Turret Test", group = "Vision")
public class TurretTest extends OpMode {

    private Turret turret;
    private double deg;
    private long startNano;
    private String lastAction = "idle";
    private boolean mirrorB = Turret.MIRROR_B;

    @Override
    public void init() {
        turret = Turret.find(hardwareMap);
        startNano = System.nanoTime();
        if (turret != null) {
            // Start from wherever the servo sits, not from a commanded centre.
            deg = (turret.reported() - Turret.SERVO_CENTER) * Turret.SERVO_DEG_PER_UNIT;
        }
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

        if (gamepad1.yWasPressed() || gamepad2.yWasPressed()) {
            mirrorB = !mirrorB;
            Turret.MIRROR_B = mirrorB;
        }

        double dir = (gamepad1.dpad_right || gamepad2.dpad_right ? 1 : 0)
                   - (gamepad1.dpad_left || gamepad2.dpad_left ? 1 : 0);
        double scale = (gamepad1.right_bumper || gamepad2.right_bumper) ? 0.2 : 1.0;
        boolean sweep = gamepad1.x || gamepad2.x;
        boolean center = gamepad1.a || gamepad2.a;

        double powerCmd = 0;
        if (turret.isContinuous()) {
            if (sweep) {
                double t = (System.nanoTime() - startNano) / 1e9;
                powerCmd = Math.sin(t * Math.PI) > 0 ? 0.25 : -0.25;   // 1 s each way
                lastAction = "SWEEP " + (powerCmd > 0 ? "right" : "left");
            } else if (dir != 0) {
                powerCmd = dir * 0.25 * scale;
                lastAction = "JOG " + (dir > 0 ? "right" : "left");
            } else if (center) {
                lastAction = "STOP";
            }
            turret.setPower(powerCmd);
        } else {
            if (sweep) {
                double t = (System.nanoTime() - startNano) / 1e9;
                deg = 30 * Math.sin(t * Math.PI);                        // +/-30 deg sweep
                lastAction = "SWEEP";
            } else if (dir != 0) {
                deg += dir * 2.0 * scale;
                lastAction = "JOG " + (dir > 0 ? "right" : "left");
            } else if (center) {
                deg = 0;
                lastAction = "CENTER";
            } else {
                lastAction = "hold";
            }
            deg = Math.max(MIN_DEG, Math.min(MAX_DEG, deg));
            turret.setAngleDeg(deg);
        }

        telemetry.addData("turret", turret.describe());
        telemetry.addData("mode", turret.isContinuous() ? "continuous (power)" : "position (degrees)");
        telemetry.addData("action", lastAction);
        telemetry.addData("dpad L / R", gamepad1.dpad_left + " / " + gamepad1.dpad_right);
        telemetry.addData("command", turret.isContinuous() ? powerCmd : deg);
        telemetry.addData("servo A out", turret.reported());
        telemetry.addData("servo B out", turret.reportedB());
        telemetry.addData("MIRROR_B (Y toggles)", Turret.MIRROR_B);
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
