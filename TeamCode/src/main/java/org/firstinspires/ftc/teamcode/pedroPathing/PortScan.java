package org.firstinspires.ftc.teamcode.pedroPathing;

import android.util.Log;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Wiggles EVERY motor and servo that the active config names, one at a time, and logs the result.
 * Works with any config - it reads the HardwareMap, it does not ask for fixed names.
 *
 * Motors: 0.15 power for 700 ms, then judged by encoder ticks + current.
 *         No ticks and no current = nothing plugged into that port.
 * Servos: no feedback exists, so it only nudges 0.30 -> 0.70 and you watch which mechanism moves.
 *
 * Robot must be on blocks, mechanisms clear. Servos never go to 0 or 1, so a
 * continuous-rotation servo creeps instead of slamming into a hard stop.
 *
 * Read the result from the laptop:  adb logcat -s PORTS
 *
 * pad1 A = run again,  pad1 B = stop.
 */
@Disabled
@TeleOp(name = "Port Scan", group = "9 Diagnostics")
public class PortScan extends LinearOpMode {
    private static final String TAG = "PORTS";

    private static final double MOTOR_POWER = 0.15;
    private static final int MOTOR_MS = 700;
    private static final double SERVO_LOW = 0.30;
    private static final double SERVO_HIGH = 0.70;
    private static final int SERVO_MS = 900;
    private static final int STEP_MS = 40;

    private final List<DcMotorEx> motors = new ArrayList<>();
    private final List<Servo> servos = new ArrayList<>();
    private final List<String> motorNames = new ArrayList<>();
    private final List<String> servoNames = new ArrayList<>();

    @Override
    public void runOpMode() {
        collect(hardwareMap);
        Log.i(TAG, "PORTS found " + motors.size() + " motors, " + servos.size() + " servos");
        for (String n : motorNames) Log.i(TAG, "PORTS in config: motor " + n);
        for (String n : servoNames) Log.i(TAG, "PORTS in config: servo " + n);

        while (opModeInInit()) {
            telemetry.addLine("PORT SCAN - robot on blocks, mechanisms clear.");
            telemetry.addLine(motors.size() + " motors, " + servos.size() + " servos in this config");
            for (String n : motorNames) telemetry.addLine("  motor " + n);
            for (String n : servoNames) telemetry.addLine("  servo " + n);
            telemetry.addLine("A after start = again, B = stop.");
            telemetry.update();
            sleep(100);
        }
        waitForStart();

        do {
            runPass();
        } while (opModeIsActive() && !gamepad1.b);

        stopEverything();
        Log.i(TAG, "PORTS done");
    }

    @SuppressWarnings("unchecked")
    private void collect(HardwareMap map) {
        List<String> mn = new ArrayList<>(map.getAllNames(DcMotorEx.class));
        Collections.sort(mn);
        for (String n : mn) {
            motors.add(map.get(DcMotorEx.class, n));
            motorNames.add(n);
        }
        List<String> sn = new ArrayList<>(map.getAllNames(Servo.class));
        Collections.sort(sn);
        for (String n : sn) {
            servos.add(map.get(Servo.class, n));
            servoNames.add(n);
        }
    }

    private void runPass() {
        Log.i(TAG, "PORTS pass start");

        for (int i = 0; i < servos.size() && opModeIsActive() && !gamepad1.b; i++) {
            String n = servoNames.get(i);
            Servo s = servos.get(i);
            servoStep(n, s, SERVO_LOW, "LOW " + SERVO_LOW);
            if (!opModeIsActive() || gamepad1.b) break;
            servoStep(n, s, SERVO_HIGH, "HIGH " + SERVO_HIGH);
            s.setPosition((SERVO_LOW + SERVO_HIGH) / 2);
        }

        for (int i = 0; i < motors.size() && opModeIsActive() && !gamepad1.b; i++) {
            motorStep(motorNames.get(i), motors.get(i));
        }

        Log.i(TAG, "PORTS pass end");
    }

    private void servoStep(String name, Servo s, double pos, String phase) {
        s.setPosition(pos);
        banner("SERVO " + name + "  " + phase + "  (watch it move)");
        Log.i(TAG, "PORTS servo " + name + " phase=" + phase + " type=" + s.getClass().getSimpleName());
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && !gamepad1.b && t.milliseconds() < SERVO_MS) sleep(STEP_MS);
    }

    private void motorStep(String name, DcMotorEx m) {
        banner("MOTOR " + name + "  power " + MOTOR_POWER);
        m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        m.setPower(0);
        sleep(60);

        int start = m.getCurrentPosition();
        double maxAmp = 0;
        m.setPower(MOTOR_POWER);
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && !gamepad1.b && t.milliseconds() < MOTOR_MS) {
            maxAmp = Math.max(maxAmp, m.getCurrent(CurrentUnit.AMPS));
            sleep(STEP_MS);
        }
        m.setPower(0);
        sleep(120);
        int ticks = Math.abs(m.getCurrentPosition() - start);

        boolean present = ticks > 20 || maxAmp > 0.10;
        String verdict = present ? "CONNECTED" : "EMPTY";
        Log.i(TAG, "PORTS motor " + name + " ticks=" + ticks
                + " amp=" + String.format("%.2f", maxAmp) + " => " + verdict);
        telemetry.addLine("MOTOR " + name + " ticks=" + ticks
                + " A=" + String.format("%.2f", maxAmp) + " " + verdict);
        telemetry.update();
    }

    private void banner(String line) {
        telemetry.addLine(line);
        telemetry.update();
        Log.i(TAG, "PORTS now " + line);
    }

    private void stopEverything() {
        for (DcMotorEx m : motors) m.setPower(0);
        for (Servo s : servos) s.setPosition((SERVO_LOW + SERVO_HIGH) / 2);
    }
}
