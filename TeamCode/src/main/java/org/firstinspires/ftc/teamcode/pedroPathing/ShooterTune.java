package org.firstinspires.ftc.teamcode.pedroPathing;

import android.util.Log;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import java.util.List;

/**
 * Shooter Tune — find the flywheel power that puts the disc in the goal at a measured distance,
 * then log the row that goes into {@link ShooterCalc#TABLE}.
 *
 *   right trigger (hold) .. spin at the set power
 *   right bumper ......... reverse (clear a jam)
 *   left trigger (hold) .. feed
 *   left bumper .......... feed reverse
 *   dpad down / up ....... MORE / less power (down = too short, up = too high)
 *   left stick Y ......... coarse power
 *   X .................... load the table power for the current range (good starting point)
 *   Y .................... (unused)
 *   A .................... log the row: SHOOTER_TUNE {distance_in, wheel_rpm}
 *
 * The distance comes from the hive tags through {@link ShooterCalc#distanceFromArea}. Fire, watch
 * where it lands, trim, fire again. When it goes in, press A: the logged pair is already in
 * {@code {distance_in, power}} form and can be pasted into the table as-is.
 */
@Configurable
@Disabled
@TeleOp(name = "Shooter Tune", group = "9 Diagnostics")
public class ShooterTune extends OpMode {

    public static String LIMELIGHT_NAME = "limelight";
    public static int PIPELINE = 1;
    /** Red hive tags only, for now. */
    public static int[] HIVE_TAGS = CompetitionTeleOp.RED_HIVE_TAGS;
    public static double TRIM_STEP = 0.01;         // dpad
    public static double STICK_STEP = 0.004;       // power per loop at full stick
    public static double TRIM_REPEAT_MS = 90;
    public static double MAX_POWER = 1.0;
    public static boolean VOLTAGE_COMP = true;
    public static double NOMINAL_VOLTAGE = 13.0;
    public static double REVERSE_POWER = -0.5;
    public static double FEED_POWER = 1.0;
    public static double REVERSE_FEED_POWER = -0.6;
    public static double TRIGGER_DEADBAND = 0.1;
    /** Smoothing on the logged wheel speed, so an ill-timed A press logs the settled speed. */
    public static double RPM_FILTER = 0.15;
    /** "Settled" when the raw speed is within this many rpm of the smoothed value. */
    public static double SETTLED_RPM = 120;
    /** How long a held speed stays usable for an A press after the wheel is released. */
    public static long RPM_MEMORY_MS = 8000;

    private Limelight3A limelight;
    private DcMotor shooterA, shooterB, intake;

    private double power = 0.6;
    private double applied;                 // what the wheel actually got this loop
    private double range = -1;
    private double hiveTa;
    private int tagCount;
    private int nearestTagId = -1;
    private double nearestTx;
    private double nearestTy;
    private double smoothRpm;
    /** Last speed the wheel actually held, so A still logs a number if pressed after release. */
    private double lastSettledRpm;
    private long lastSettledMs;
    private double batteryVoltage = 12.5;
    private long lastTrimMs, lastLogMs;

    @Override
    public void init() {
        // Red hive only for now, so use the red constant.
        ShooterCalc.DIST_K = java.util.Arrays.equals(HIVE_TAGS, CompetitionTeleOp.BLUE_HIVE_TAGS)
                ? 3.57 : ShooterCalc.DIST_K_RED;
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
                try { intake = hardwareMap.get(DcMotor.class, name); } catch (Exception ignored) { }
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
        readHive();
        readBattery();

        // ---- power ----
        long nowMs = System.currentTimeMillis();
        boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
        if (up || down) {
            boolean edge = gamepad1.dpadUpWasPressed() || gamepad1.dpadDownWasPressed();
            if (edge || nowMs - lastTrimMs > TRIM_REPEAT_MS) {
                power += down ? TRIM_STEP : -TRIM_STEP;   // down = too short = more power
                lastTrimMs = nowMs;
            }
        }
        power += -gamepad1.left_stick_y * STICK_STEP;
        power = clamp(power, 0, MAX_POWER);

        if (gamepad1.xWasPressed()) {
            // Table is in wheel RPM now: start at the power that would produce it open loop.
            double rpmFromTable = ShooterCalc.rpmForDistance(range);
            if (!Double.isNaN(rpmFromTable)) {
                power = clamp(rpmFromTable / CompetitionTeleOp.SHOOTER_RPM_AT_FULL_POWER, 0, MAX_POWER);
            }
        }

        // ---- wheel ----
        applied = 0;
        if (gamepad1.right_bumper) applied = REVERSE_POWER;          // bumper = reverse (jam)
        else if (gamepad1.right_trigger > TRIGGER_DEADBAND) applied = power;   // trigger = shoot

        double scaled = VOLTAGE_COMP && batteryVoltage > 10
                ? clamp(applied * NOMINAL_VOLTAGE / batteryVoltage, -1, 1) : applied;
        double p = LimelightAim.SHOOTER_INVERT ? -scaled : scaled;
        if (shooterA != null) shooterA.setPower(p);
        if (shooterB != null) shooterB.setPower(LimelightAim.SHOOTER_B_REVERSED ? -p : p);

        // ---- feeder ----
        double feed = 0;
        if (gamepad1.left_bumper) feed = REVERSE_FEED_POWER;
        else if (gamepad1.left_trigger > TRIGGER_DEADBAND) feed = FEED_POWER * gamepad1.left_trigger;
        if (intake != null) intake.setPower(feed);

        // ---- record ----
        // Smooth the wheel speed so pressing A during spin-up cannot log a half-speed row.
        double nowRpm = wheelRpm();
        if (applied == 0) smoothRpm = 0;                     // new spin starts clean
        else smoothRpm = smoothRpm <= 0 ? nowRpm : smoothRpm + RPM_FILTER * (nowRpm - smoothRpm);
        boolean settled = applied > 0.05 && Math.abs(nowRpm - smoothRpm) < SETTLED_RPM;
        if (settled) {
            lastSettledRpm = smoothRpm;
            lastSettledMs = System.currentTimeMillis();
        }
        if (gamepad1.aWasPressed()) {
            // Pressed after letting go? Still log the speed it was holding a moment ago.
            boolean recentlySpun = lastSettledRpm > 0
                    && System.currentTimeMillis() - lastSettledMs < RPM_MEMORY_MS;
            double loggedRpm = applied > 0.05 ? smoothRpm : (recentlySpun ? lastSettledRpm : 0);
            String note = loggedRpm <= 0 ? "NO SPIN YET"
                    : applied > 0.05 ? (settled ? "settled" : "spinning up")
                    : String.format("wheel released %.1f s ago", (System.currentTimeMillis() - lastSettledMs) / 1000.0);
            Log.i("SHOOTER_TUNE", String.format("{%.0f, %.0f},  // tag=%d power=%.2f tags=%d V=%.1f %s",
                    range, loggedRpm, nearestTagId, power, tagCount, batteryVoltage, note));
        }

        telemetry.addData("range in", "%.1f  (tag %d, tx %.1f, ty %.1f)", range, nearestTagId, nearestTx, nearestTy);
        telemetry.addData("hive ta / tags", String.format("%.5f / %d", hiveTa, tagCount));
        telemetry.addData("set power", "%.2f", power);
        telemetry.addData("wheel output", "%.2f (%.0f rpm, smooth %.0f%s)", applied, nowRpm, smoothRpm,
                settled ? ", settled" : ", spinning up");
        telemetry.addData("feeder", "%.2f", feed);
        telemetry.addData("battery", "%.1f V -> %.2f", batteryVoltage, scaled);
        telemetry.addData("table rpm here", "%.0f%s", ShooterCalc.rpmForDistance(range),
                range > 0 && range < ShooterCalc.SHOT_MIN_RANGE_IN ? "   TOO CLOSE (<45, will not score)" : "");
        telemetry.addLine("RT=spin RB=reverse LT=feed LB=feed rev dpad=trim X=table A=log");
        telemetry.update();

        // Trace once a second so the calibration can be read from the laptop.
        if (nowMs - lastLogMs > 1000) {
            lastLogMs = nowMs;
            Log.i("SHOOTER_RANGE", String.format("range=%.1f tag=%d tx=%.1f ty=%.2f ta=%.5f tags=%d DIST_K=%.2f power=%.2f rpm=%.0f V=%.1f",
                    range, nearestTagId, nearestTx, nearestTy, hiveTa, tagCount, ShooterCalc.DIST_K, applied, wheelRpm(), batteryVoltage));
        }
    }

    private void readBattery() {
        try {
            if (hardwareMap.voltageSensor != null && hardwareMap.voltageSensor.iterator().hasNext()) {
                batteryVoltage = hardwareMap.voltageSensor.iterator().next().getVoltage();
            }
        } catch (Exception ignored) { }
    }

    private void readHive() {
        if (limelight == null) return;
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) return;
        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (tags == null) return;

        hiveTa = 0;
        tagCount = 0;
        nearestTagId = -1;
        for (LLResultTypes.FiducialResult t : tags) {
            for (int id : HIVE_TAGS) {
                if (t.getFiducialId() == id) {
                    if (t.getTargetArea() > hiveTa) {
                        hiveTa = t.getTargetArea();
                        nearestTagId = id;      // the tag the range actually came from
                        nearestTx = t.getTargetXDegrees();
                        nearestTy = t.getTargetYDegrees();
                    }
                    tagCount++;
                }
            }
        }
        range = ShooterCalc.distanceFromArea(hiveTa);
    }

    /** Wheel RPM from the motor encoder: ticks/s -> motor rev/s -> wheel rev/s -> RPM. */
    private double wheelRpm() {
        DcMotor enc = shooterB != null ? shooterB : shooterA;   // B is the motor with the encoder
        if (!(enc instanceof DcMotorEx)) return 0;
        double ticks = Math.abs(((DcMotorEx) enc).getVelocity());
        double motorRpm = ticks * 60.0 / CompetitionTeleOp.SHOOTER_MOTOR_CPR;
        return motorRpm * CompetitionTeleOp.SHOOTER_WHEEL_PER_MOTOR;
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
