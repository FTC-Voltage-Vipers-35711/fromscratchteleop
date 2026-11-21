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
        java.util.TreeSet<String> candidates = new java.util.TreeSet<>();
        for (String name : hardwareMap.getAllNames(DcMotor.class)) {
            if (name.toLowerCase().contains("shoot")) candidates.add(name);
        }
        for (String name : LimelightAim.SHOOTER_NAMES) {
            try {
                if (hardwareMap.get(DcMotor.class, name) != null) candidates.add(name);
            } catch (Exception ignored) { }   // absent names throw; that is expected
        }
        for (String name : candidates) {
            DcMotor m;
            try { m = hardwareMap.get(DcMotor.class, name); } catch (Exception e) { continue; }
            if (m == null) continue;
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            if (a == null) a = m; else if (b == null) { b = m; break; }
        }
        telemetry.addData("shooter A", a == null ? "not found" : a.getDeviceName());
        telemetry.addData("shooter B", b == null ? "not found" : b.getDeviceName());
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
        com.qualcomm.robotcore.hardware.DcMotor enc = b != null ? b : a;
        if (enc instanceof com.qualcomm.robotcore.hardware.DcMotorEx) {
            double motorRpm = Math.abs(((com.qualcomm.robotcore.hardware.DcMotorEx) enc).getVelocity()) * 60.0
                    / CompetitionTeleOp.SHOOTER_MOTOR_CPR;
            telemetry.addData("motor rpm", "%.0f", motorRpm);
            telemetry.addData("wheel rpm (x ratio)", "%.0f", motorRpm * CompetitionTeleOp.SHOOTER_WHEEL_PER_MOTOR);
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        if (a != null) a.setPower(0);
        if (b != null) b.setPower(0);
    }
}
