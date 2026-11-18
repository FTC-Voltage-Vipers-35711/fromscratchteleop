package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

/**
 * Flywheel wiring test. Finds both shooter motors by name and spins them together.
 *
 *   A = 25%   B = 50%   X = 100%   release = 0
 *
 * Both wheels should spin the SAME way (into the hood). If one blows backwards, flip
 * LimelightAim.SHOOTER_B_REVERSED (this test uses the same flag).
 */
@TeleOp(name = "Shooter Test", group = "Vision")
public class ShooterTest extends OpMode {

    private DcMotor a, b;
    private double power = 0;

    @Override
    public void init() {
        for (String name : LimelightAim.SHOOTER_NAMES) {
            if (a == null) {
                try {
                    a = hardwareMap.get(DcMotor.class, name);
                    if (a != null) a.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                } catch (Exception ignored) { }
            } else if (b == null) {
                try {
                    b = hardwareMap.get(DcMotor.class, name);
                    if (b != null) b.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                } catch (Exception ignored) { }
            }
        }
        telemetry.addData("shooter A", a == null ? "not found" : "found");
        telemetry.addData("shooter B", b == null ? "not found" : "found");
        telemetry.update();
    }

    @Override
    public void loop() {
        power = gamepad1.x ? 1.0 : gamepad1.b ? 0.5 : gamepad1.a ? 0.25 : 0;

        double p = LimelightAim.SHOOTER_INVERT ? -power : power;
        if (a != null) a.setPower(p);
        if (b != null) b.setPower(LimelightAim.SHOOTER_B_REVERSED ? -p : p);

        telemetry.addData("shooter A", a == null ? "not found" : a.getPower());
        telemetry.addData("shooter B", b == null ? "not found" : b.getPower());
        telemetry.addData("SHOOTER_B_REVERSED", LimelightAim.SHOOTER_B_REVERSED);
        telemetry.addData("SHOOTER_INVERT", LimelightAim.SHOOTER_INVERT);
        telemetry.addData("command", power);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (a != null) a.setPower(0);
        if (b != null) b.setPower(0);
    }
}
