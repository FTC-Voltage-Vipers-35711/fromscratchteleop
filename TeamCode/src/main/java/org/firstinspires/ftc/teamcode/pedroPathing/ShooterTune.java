package org.firstinspires.ftc.teamcode.pedroPathing;

import android.util.Log;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import java.util.List;

/**
 * Shooter Tune — find the flywheel power that actually reaches the goal, at whatever distance
 * the robot is standing.
 *
 *   right trigger (hold) = spin at the set power
 *   left stick Y         = set power (coarse)
 *   dpad up / down       = 1 % trim
 *   A                    = record this (distance, power, rpm) point to logcat
 *   right bumper         = reverse (clear a jam)
 *
 * Distance comes from the hive tags 38/39 via DIST_K. Fire a ball, watch where it lands,
 * adjust, fire again. When it goes in, press A and the line SHOOTER_TUNE appears in logcat
 * with the distance and power — then the table can be filled from measurements instead of
 * guesses.
 */
@Configurable
@TeleOp(name = "Shooter Tune", group = "Vision")
public class ShooterTune extends OpMode {

    public static String LIMELIGHT_NAME = "limelight";
    public static int PIPELINE = 1;
    /** Blue hive tags, same pair the TeleOp uses. */
    public static int[] HIVE_TAGS = {38, 39};
    public static double STICK_STEP = 0.004;      // power per loop at full stick
    public static double TRIM_STEP = 0.01;        // dpad
    public static double MAX_POWER = 1.0;
    public static boolean VOLTAGE_COMP = true;
    public static double NOMINAL_VOLTAGE = 13.0;
    /** Feeder: left trigger runs the intake, left bumper reverses it. */
    public static double INTAKE_POWER = 1.0;
    public static double TRIGGER_DEADBAND = 0.1;

    private Limelight3A limelight;
    private DcMotor shooterA, shooterB;
    private DcMotor intake;

    private double power = 0.3;
    private double range = -1;
    private double hiveTa;
    private int tagCount;
    private double batteryVoltage = 12.5;
    private long lastLogMs;

    @Override
    public void init() {
        try {
            limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
            limelight.pipelineSwitch(PIPELINE);
            limelight.setPollRateHz(20);
            limelight.start();
        } catch (Exception e) {
            limelight = null;
        }

        java.util.TreeSet<String> names = new java.util.TreeSet<>();
        for (String name : hardwareMap.getAllNames(DcMotor.class)) {
            if (name.toLowerCase().contains("shoot")) names.add(name);
        }
        for (String name : names) {
            DcMotor m;
            try { m = hardwareMap.get(DcMotor.class, name); } catch (Exception e) { continue; }
            if (m == null) continue;
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            if (shooterA == null) shooterA = m;
            else if (shooterB == null) { shooterB = m; break; }
        }

        for (String name : hardwareMap.getAllNames(DcMotor.class)) {
            if (name.toLowerCase().contains("intake")) {
                try {
                    intake = hardwareMap.get(DcMotor.class, name);
                } catch (Exception ignored) { }
                break;
            }
        }

        telemetry.addData("limelight", limelight == null ? "missing" : "ok");
        telemetry.addData("feeder", intake == null ? "not found" : intake.getDeviceName());
        telemetry.addData("shooter", (shooterA == null ? "none" : shooterA.getDeviceName())
                + " / " + (shooterB == null ? "none" : shooterB.getDeviceName()));
        telemetry.addData("hive tags", java.util.Arrays.toString(HIVE_TAGS));
        telemetry.update();
    }

    @Override
    public void loop() {
        if (gamepad1.dpad_up) power += TRIM_STEP;
        if (gamepad1.dpad_down) power -= TRIM_STEP;
        power += -gamepad1.left_stick_y * STICK_STEP;
        power = clamp(power, 0, MAX_POWER);

        double applied = 0;
        if (gamepad1.right_trigger > 0.1) {
            applied = -0.5;                      // trigger = reverse now
        } else if (gamepad1.right_bumper) {
            applied = power;                     // bumper = spin the shot way
        }
        try {
            if (hardwareMap.voltageSensor != null && hardwareMap.voltageSensor.iterator().hasNext()) {
                batteryVoltage = hardwareMap.voltageSensor.iterator().next().getVoltage();
            }
        } catch (Exception ignored) { }
        double scaled = VOLTAGE_COMP && batteryVoltage > 10
                ? clamp(applied * NOMINAL_VOLTAGE / batteryVoltage, -1, 1)
                : applied;
        double p = LimelightAim.SHOOTER_INVERT ? -scaled : scaled;
        if (shooterA != null) shooterA.setPower(p);
        if (shooterB != null) shooterB.setPower(LimelightAim.SHOOTER_B_REVERSED ? -p : p);

        readHive();

        if (gamepad1.aWasPressed()) {
            Log.i("SHOOTER_TUNE", String.format("d=%.1f power=%.2f rpm=%.0f tags=%d", range, applied, rpm(), tagCount));
        }

        telemetry.addData("range in", range);
        telemetry.addData("hive ta", hiveTa);
        telemetry.addData("hive tags seen", tagCount);
        double intakePower = 0;
        if (gamepad1.left_bumper) intakePower = -0.6;
        else if (gamepad1.left_trigger > TRIGGER_DEADBAND) intakePower = INTAKE_POWER * gamepad1.left_trigger;
        if (intake != null) intake.setPower(intakePower);

        telemetry.addData("feeder power", intakePower);
        telemetry.addData("set power", power);
        telemetry.addData("applied", applied);
        telemetry.addData("battery V / scaled", String.format("%.1f -> %.2f", batteryVoltage, scaled));
        telemetry.addData("rpm", rpm());
        telemetry.addData("dist K", ShooterCalc.DIST_K);
        telemetry.addLine("RB=spin  LT=feed  LB=feed reverse  stick=power  A=record  RT=wheel reverse");
        telemetry.update();

        // Range/K trace once a second, so the laptop can read the calibration off logcat.
        long nowMs = System.currentTimeMillis();
        if (nowMs - lastLogMs > 1000) {
            lastLogMs = nowMs;
            Log.i("SHOOTER_RANGE", String.format("range=%.1f ta=%.5f tags=%d DIST_K=%.2f power=%.2f rpm=%.0f V=%.1f",
                    range, hiveTa, tagCount, ShooterCalc.DIST_K, applied, rpm(), batteryVoltage));
        }
    }

    private void readHive() {
        if (limelight == null) return;
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) return;
        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (tags == null) return;

        hiveTa = 0;
        tagCount = 0;
        for (LLResultTypes.FiducialResult t : tags) {
            for (int id : HIVE_TAGS) {
                if (t.getFiducialId() == id) {
                    hiveTa = Math.max(hiveTa, t.getTargetArea());
                    tagCount++;
                }
            }
        }
        range = ShooterCalc.distanceFromArea(hiveTa);
    }

    private double rpm() {
        if (!(shooterA instanceof DcMotorEx)) return 0;
        return ((DcMotorEx) shooterA).getVelocity() * 60.0 / 6000.0;   // raw, roughly normalised
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    @Override
    public void stop() {
        if (intake != null) intake.setPower(0);
        if (shooterA != null) shooterA.setPower(0);
        if (shooterB != null) shooterB.setPower(0);
        if (limelight != null) limelight.stop();
    }
}
