package org.firstinspires.ftc.teamcode.pedroPathing;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.hardware.Servo;
@Disabled
@TeleOp(name = "Shoot & Intake Test", group = "Main")
public class aMadeFromScratchTeleop extends OpMode {
    Robot robot = new Robot();

    @Override
    public void init() {
        robot.init(hardwareMap);
    }

    @Override
    public void loop() {


        if (gamepad2.b) {
            robot.setIntakeBlockerPower(0.1);
        }
        else {
            robot.setIntakeBlockerPower(0.45);
        }

        robot.setTurretTurn(gamepad2.left_stick_x);

        double raw = gamepad2.right_trigger-gamepad2.left_trigger;

        double clamped = Math.min(0.8, raw);

        robot.setShootSpeed(clamped);

        if (gamepad2.right_bumper) {
            robot.setIntakeSpeed(-1);
            robot.setIntakeSpeed2(1);
        }
        else if (gamepad2.left_bumper) {
            robot.setIntakeSpeed2(-1);
            robot.setIntakeSpeed(1);
        }
        else {
            robot.setIntakeSpeed2(0);
            robot.setIntakeSpeed(0);
        }

        /*if (gamepad1.a) {
            robot.setServoSpeed(-1);
        }
        else if (gamepad1.aWasReleased()) {
            robot.setServoSpeed(-0.5);
        }
        else robot.setServoSpeed(0.4);*/

        double forward = -gamepad1.left_stick_y;
        double right = gamepad1.left_stick_x;
        double rotate = gamepad1.right_stick_x / 4;

        robot.drive(forward,right,rotate);

    }
}


class Robot {
    private DcMotor shootLeft;
    private DcMotor shootRight;
    private DcMotor intake;
    private DcMotor intake2;
    private DcMotor frontLeftMotor;
    private DcMotor frontRightMotor;
    private DcMotor backLeftMotor;
    private DcMotor backRightMotor;
    private Servo flowerServo;
    private Servo turretServoLeft;
    private Servo turretServoRight;
    private Servo intakeBlocker;

    public void init(HardwareMap hardwareMap) {

        intakeBlocker = hardwareMap.servo.get("intakeBlocker");

        turretServoLeft = hardwareMap.servo.get("turretServoLeft");
        turretServoRight = hardwareMap.servo.get("turretServoRight");

        shootLeft = hardwareMap.dcMotor.get("shootLeft");
        shootRight = hardwareMap.dcMotor.get("shootRight");

        intake = hardwareMap.get(DcMotor.class, "intakeMotor");
        intake.setDirection(DcMotorSimple.Direction.FORWARD);

        intake2 = hardwareMap.get(DcMotor.class, "intakeMotor2");
        intake2.setDirection(DcMotorSimple.Direction.FORWARD);

        frontLeftMotor = hardwareMap.dcMotor.get("front_left");
        frontRightMotor = hardwareMap.dcMotor.get("front_right");
        backLeftMotor = hardwareMap.dcMotor.get("back_left");
        backRightMotor = hardwareMap.dcMotor.get("back_right");

        shootLeft.setDirection(DcMotor.Direction.FORWARD);
        shootRight.setDirection(DcMotor.Direction.REVERSE);

        backRightMotor.setDirection(DcMotor.Direction.FORWARD);
        frontRightMotor.setDirection(DcMotor.Direction.FORWARD);
        backLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        frontLeftMotor.setDirection(DcMotor.Direction.FORWARD);

        frontLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        flowerServo = hardwareMap.get(Servo.class, "flowerServo");
    }
    public void setIntakeBlockerPower(double intakeBlockerPower){
        intakeBlocker.setPosition(intakeBlockerPower);
    }
    public void setTurretTurn(double turretTurn) {
        turretServoLeft.setPosition(turretTurn);
        turretServoRight.setPosition(turretTurn);
    }
    public void setShootSpeed(double shootSpeed) {
        shootLeft.setPower(shootSpeed);
        shootRight.setPower(shootSpeed);
    }
    public void setServoSpeed(double speed){
        flowerServo.setPosition(speed);
    }
    public void setIntakeSpeed(double intakeSpeed){
        intake.setPower(intakeSpeed);
    }
    public void setIntakeSpeed2(double intakeSpeed2) {
        intake2.setPower(intakeSpeed2);
    }


    private void setPowers(double frontLeftPower, double frontRightPower, double backLeftPower, double backRightPower) {
        double maxSpeed = 1.0;
        maxSpeed = Math.max(maxSpeed, Math.abs(frontLeftPower));
        maxSpeed = Math.max(maxSpeed, Math.abs(frontRightPower));
        maxSpeed = Math.max(maxSpeed, Math.abs(backLeftPower));
        maxSpeed = Math.max(maxSpeed, Math.abs(backRightPower));

        frontLeftPower /= maxSpeed;
        frontRightPower /= maxSpeed;
        backLeftPower /= maxSpeed;
        backRightPower /= maxSpeed;

        frontLeftMotor.setPower(frontLeftPower);
        frontRightMotor.setPower(frontRightPower);
        backLeftMotor.setPower( backLeftPower);
        backRightMotor.setPower(backRightPower);
    }

    public void drive(double forward, double right, double rotate) {
        double frontLeftPower = Range.clip(forward + right + rotate, -1.0, 1.0);
        double frontRightPower = Range.clip(forward - right - rotate, -1.0, 1.0);
        double backLeftPower = Range.clip(forward - right + rotate, -1.0, 1.0);
        double backRightPower = Range.clip(forward + right - rotate, -1.0, 1.0);

        setPowers(frontLeftPower, frontRightPower, backLeftPower, backRightPower);
    }
}

