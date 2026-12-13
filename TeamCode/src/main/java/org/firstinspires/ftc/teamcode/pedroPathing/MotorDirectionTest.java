package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 * Spins ONE drive motor at a time (held button) at low power, using the SAME names and
 * directions as Constants.driveConstants. Robot must be on blocks (wheels off the floor).
 *
 * Hold:  X = front left,  Y = front right,  A = back left,  B = back right
 *
 * Every wheel should turn so the TOP of the wheel moves toward the FRONT of the robot
 * (as if the robot were rolling forward). Report any wheel that turns the other way,
 * or any button that spins a different wheel than the one named.
 */
@Disabled
@TeleOp(name = "Motor Direction Test", group = "9 Diagnostics")
public class MotorDirectionTest extends LinearOpMode {
    private static final double POWER = 0.3;

    @Override
    public void runOpMode() {
        DcMotor fl = hardwareMap.get(DcMotor.class, "front_left_motor");
        DcMotor fr = hardwareMap.get(DcMotor.class, "front_right_motor");
        DcMotor bl = hardwareMap.get(DcMotor.class, "back_left_motor");
        DcMotor br = hardwareMap.get(DcMotor.class, "back_right_motor");

        // Same directions as Constants.driveConstants
        fl.setDirection(DcMotorSimple.Direction.REVERSE);
        bl.setDirection(DcMotorSimple.Direction.FORWARD);
        fr.setDirection(DcMotorSimple.Direction.REVERSE);
        br.setDirection(DcMotorSimple.Direction.REVERSE);

        telemetry.addLine("ROBOT ON BLOCKS. Hold X=front left, Y=front right, A=back left, B=back right.");
        telemetry.addLine("Each wheel's TOP should move toward the FRONT of the robot.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            fl.setPower(gamepad1.x ? POWER : 0);
            fr.setPower(gamepad1.y ? POWER : 0);
            bl.setPower(gamepad1.a ? POWER : 0);
            br.setPower(gamepad1.b ? POWER : 0);

            telemetry.addData("X  front_left_motor", gamepad1.x ? "spinning" : "-");
            telemetry.addData("Y  front_right_motor", gamepad1.y ? "spinning" : "-");
            telemetry.addData("A  back_left_motor", gamepad1.a ? "spinning" : "-");
            telemetry.addData("B  back_right_motor", gamepad1.b ? "spinning" : "-");
            telemetry.update();
        }

        fl.setPower(0);
        fr.setPower(0);
        bl.setPower(0);
        br.setPower(0);
    }
}
