package org.firstinspires.ftc.teamcode.pedroPathing;

import android.util.Log;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import java.io.File;
import java.io.FileWriter;
import java.io.PrintWriter;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * Shooter Distance Tuner OpMode
 *
 * Drive to different distances, adjust RPM with D-pad Up/Down until shots go in,
 * then press A to record that shot (battery voltage, RPM, Limelight distance/ta/tx/ty).
 *
 * Everything is saved on the Control Hub so it can be pulled & analyzed later:
 *   /sdcard/FIRST/shooter_tuning_log.csv   (append-only log of every recorded shot)
 *   /sdcard/FIRST/shooter_calc_table.txt   (sorted distance -> RPM table ready for ShooterCalc)
 *
 * Controls (Gamepad 1 drives; buttons & d-pad work on Gamepad 1 OR Gamepad 2):
 *   Left/Right Sticks   Drive to test distance
 *   D-pad UP / DOWN     Increase / decrease target RPM by 50 RPM
 *   D-pad LEFT / RIGHT  Manual turret turn (otherwise Limelight tracks hive)
 *   Left Trigger        Intake stage 1 only (pollen blocker CLOSED)
 *   Right Trigger       Spin up to target RPM (0.9s law) & shoot when ready
 *   Right Bumper        Flush (blocker OPEN, shooter + both intakes REVERSE)
 *   A                   RECORD this shot (voltage, RPM, distance, ta, tx, ty)
 *   X                   UNDO last recorded shot
 *   Y                   Toggle BLUE / RED alliance tags
 */
@TeleOp(name = "Shooter Distance Tuner", group = "9 Tuning")
public class ShooterTuningOpMode extends OpMode {

    // =========================================================================
    // TUNING CONSTANTS (same setup as SimpleCompTeleOp)
    // =========================================================================
    static final double START_RPM = 2000.0;
    static final double RPM_STEP  = 50.0;     // each D-pad Up/Down tap changes RPM by this much
    static final double MIN_RPM   = 800.0;
    static final double MAX_RPM   = 2600.0;

    static final double BLOCKER_OPEN   = 0.630;
    static final double BLOCKER_CLOSED = 0.310;

    static final double  TURRET_STOP         = 0.50;
    static final double  TURRET_LEFT         = 0.15;
    static final double  TURRET_RIGHT        = 0.85;
    static final boolean TURRET_MIRROR_RIGHT = false;

    static final double INTAKE_FIRST_IN   = -1.0;
    static final double INTAKE_SECOND_IN  = -1.0;
    static final double INTAKE_FIRST_OUT  =  1.0;
    static final double INTAKE_SECOND_OUT =  1.0;

    public static boolean WAIT_FOR_READY_TO_FEED = true;

    // 0.9s Spinup parameters
    static final double SHOOTER_RPM_AT_FULL_POWER = 2570.0;
    static final double SHOOTER_MOTOR_CPR         = 28.0;
    static final double SHOOTER_WHEEL_PER_MOTOR   = 0.5;
    static final double SHOOTER_REVERSE_POWER     = -0.60;

    static final double SPINUP_BOOST_RPM = 200.0;
    static final double BOOST_LEAD_S     = 0.20;
    static final double RPM_P            = 0.0005;
    static final double RPM_I            = 0.0015;
    static final double RPM_D            = 0.00004;
    static final double RPM_INTEGRAL_MAX = 1500.0;

    static final double READY_LOW_RPM  = 200.0;
    static final double READY_HIGH_RPM = 120.0;
    static final double GATE_HYST_RPM  = 250.0;
    static final double MAX_RISE_RPM_S = 800.0;
    static final long   READY_HOLD_MS  = 120;

    // Limelight
    static final int    LIMELIGHT_PIPELINE = 1;
    static final int[]  BLUE_HIVE_TAGS     = {38, 39, 40, 41, 42, 43, 44, 45};
    static final int[]  RED_HIVE_TAGS      = {30, 31, 32, 33, 34, 35, 36, 37};
    static final double AIM_DIR            = -1.0;
    static final double AIM_KP             = 0.025;
    static final double AIM_MAX_POWER      = 0.25;
    static final double AIM_DEADBAND_DEG   = 2.5;
    static final long   TAG_STALE_MS       = 150;

    // Log file paths on the Control Hub
    static final String CSV_PATH   = "/sdcard/FIRST/shooter_tuning_log.csv";
    static final String TABLE_PATH = "/sdcard/FIRST/shooter_calc_table.txt";

    // =========================================================================
    // RECORDED SHOT DATA
    // =========================================================================
    private static class ShotRecord {
        final String timestamp;
        final String alliance;
        final double distIn;
        final double targetRpm;
        final double measuredRpm;
        final double shooterPower;
        final double batteryV;
        final double ta, tx, ty;
        final int tagCount;
        final String tagIds;

        ShotRecord(String timestamp, String alliance, double distIn, double targetRpm,
                   double measuredRpm, double shooterPower, double batteryV,
                   double ta, double tx, double ty, int tagCount, String tagIds) {
            this.timestamp = timestamp;
            this.alliance = alliance;
            this.distIn = distIn;
            this.targetRpm = targetRpm;
            this.measuredRpm = measuredRpm;
            this.shooterPower = shooterPower;
            this.batteryV = batteryV;
            this.ta = ta;
            this.tx = tx;
            this.ty = ty;
            this.tagCount = tagCount;
            this.tagIds = tagIds;
        }

        String toCsvRow() {
            return String.format(Locale.US,
                    "%s,%s,%.2f,%.0f,%.0f,%.3f,%.2f,%.5f,%.2f,%.2f,%d,%s",
                    timestamp, alliance, distIn, targetRpm, measuredRpm,
                    shooterPower, batteryV, ta, tx, ty, tagCount, tagIds);
        }
    }

    // =========================================================================
    // HARDWARE
    // =========================================================================
    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private DcMotor intakeFirst, intakeFinal;
    private DcMotorEx shootLeft, shootRight;
    private Servo intakeBlocker, turretServoLeft, turretServoRight;
    private Limelight3A limelight;
    private VoltageSensor batterySensor;

    // =========================================================================
    // STATE
    // =========================================================================
    private boolean isRedAlliance = false;
    private double targetRpm = START_RPM;

    // Button edge-detection (so holding a button only triggers once per press)
    private boolean prevUp, prevDown, prevA, prevX, prevY;

    // Limelight readings
    private boolean haveTag = false;
    private int tagCount = 0;
    private double targetTx = 0, targetTy = 0, targetTa = 0;
    private String visibleTagIds = "";
    private long lastTagSeenMs = 0;

    // Shooter state
    private long lastLoopNs = 0;
    private double lastRpm = 0;
    private double rpmRate = 0;
    private double rpmIntegral = 0;
    private double lastShooterPower = 0;
    private double lastShotRpm = 0;   // remembers RPM from your last RT shot even after releasing RT
    private double lastShotPower = 0;
    private boolean boostActive = false;
    private boolean gateOpen = false;
    private long gateOpenSinceMs = 0;
    private boolean encoderWorking = true;
    private long zeroRpmSinceMs = 0;

    // Recorded table in memory
    private final List<ShotRecord> recordedShots = new ArrayList<>();
    private String lastLogStatus = "Press A to record a good shot";

    @Override
    public void init() {
        ShooterCalc.DIST_K = 3.57;

        // Drive
        frontLeft  = getMotor("front_left",  "front_left_motor");
        frontRight = getMotor("front_right", "front_right_motor");
        backLeft   = getMotor("back_left",   "back_left_motor");
        backRight  = getMotor("back_right",  "back_right_motor");

        if (frontLeft  != null) frontLeft.setDirection(DcMotor.Direction.FORWARD);
        if (frontRight != null) frontRight.setDirection(DcMotor.Direction.FORWARD);
        if (backLeft   != null) backLeft.setDirection(DcMotor.Direction.REVERSE);
        if (backRight  != null) backRight.setDirection(DcMotor.Direction.FORWARD);

        for (DcMotor m : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            if (m != null) {
                m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            }
        }

        // Intake
        intakeFirst = getMotor("intakeMotor",  "intake_first");
        intakeFinal = getMotor("intakeMotor2", "intake_last");
        if (intakeFirst != null) intakeFirst.setDirection(DcMotorSimple.Direction.FORWARD);
        if (intakeFinal != null) intakeFinal.setDirection(DcMotorSimple.Direction.FORWARD);

        // Shooter
        shootLeft  = getMotorEx("shootLeft",  "shooter_left");
        shootRight = getMotorEx("shootRight", "shooter_right");
        if (shootLeft != null) {
            shootLeft.setDirection(DcMotor.Direction.FORWARD);
            shootLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
        if (shootRight != null) {
            shootRight.setDirection(DcMotor.Direction.REVERSE);
            shootRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        // Servos
        intakeBlocker    = getServo("intakeBlocker",    "blocker");
        turretServoLeft  = getServo("turretServoLeft",  "turret_servo_a");
        turretServoRight = getServo("turretServoRight", "turret_servo_b");

        // Battery voltage sensor
        for (VoltageSensor vs : hardwareMap.voltageSensor) {
            batterySensor = vs;
            break;
        }

        // Limelight
        try {
            limelight = hardwareMap.get(Limelight3A.class, "limelight");
            limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
            limelight.setPollRateHz(20);
            limelight.start();
        } catch (Exception e) {
            limelight = null;
        }

        telemetry.addLine("Shooter Distance Tuner Ready!");
        telemetry.addLine("D-pad UP/DOWN = +/-50 RPM | RT = shoot | A = record");
        telemetry.update();
    }

    @Override
    public void loop() {
        long nowNs = System.nanoTime();
        double dt = (lastLoopNs == 0) ? 0.02 : Math.min((nowNs - lastLoopNs) / 1e9, 0.1);
        lastLoopNs = nowNs;
        long nowMs = System.currentTimeMillis();

        handleTuningButtons(nowMs);
        updateDrive();
        updateLimelight(nowMs);
        updateTurret(nowMs);
        updateShooterAndIntake(dt, nowMs);
        updateTelemetry(nowMs);
    }

    @Override
    public void stop() {
        if (limelight != null) limelight.stop();
    }

    // =========================================================================
    // 1. TUNING BUTTONS (D-pad Up/Down = RPM, A = Record, X = Undo, Y = Alliance)
    // =========================================================================
    private void handleTuningButtons(long nowMs) {
        boolean up   = gamepad1.dpad_up   || gamepad2.dpad_up;
        boolean down = gamepad1.dpad_down || gamepad2.dpad_down;
        boolean a    = gamepad1.a         || gamepad2.a;
        boolean x    = gamepad1.x         || gamepad2.x;
        boolean y    = gamepad1.y         || gamepad2.y;

        if (up && !prevUp) {
            targetRpm = Range.clip(targetRpm + RPM_STEP, MIN_RPM, MAX_RPM);
        }
        if (down && !prevDown) {
            targetRpm = Range.clip(targetRpm - RPM_STEP, MIN_RPM, MAX_RPM);
        }
        if (a && !prevA) {
            recordCurrentShot(nowMs);
        }
        if (x && !prevX) {
            undoLastShot();
        }
        if (y && !prevY) {
            isRedAlliance = !isRedAlliance;
            ShooterCalc.DIST_K = isRedAlliance ? ShooterCalc.DIST_K_RED : 3.57;
        }

        prevUp   = up;
        prevDown = down;
        prevA    = a;
        prevX    = x;
        prevY    = y;
    }

    // =========================================================================
    // 2. RECORDING & SAVING TO THE CONTROL HUB
    // =========================================================================
    private void recordCurrentShot(long nowMs) {
        double liveRpm = getFlywheelRpm();
        // If you press A right after releasing RT, use the RPM/power from the shot you just took
        double recRpm   = (liveRpm > 100) ? liveRpm : lastShotRpm;
        double recPower = (liveRpm > 100) ? lastShooterPower : lastShotPower;

        double batteryV = getBatteryVoltage();
        boolean freshTag = haveTag && (nowMs - lastTagSeenMs) < 500;
        double distIn = (freshTag && targetTa > 0) ? ShooterCalc.distanceFromArea(targetTa) : -1.0;

        String time = new SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).format(new Date());
        ShotRecord rec = new ShotRecord(
                time,
                isRedAlliance ? "RED" : "BLUE",
                distIn,
                targetRpm,
                recRpm,
                recPower,
                batteryV,
                freshTag ? targetTa : 0,
                freshTag ? targetTx : 0,
                freshTag ? targetTy : 0,
                freshTag ? tagCount : 0,
                freshTag ? visibleTagIds : "none"
        );

        recordedShots.add(rec);
        Log.i("SHOOTER_TUNE", "RECORD #" + recordedShots.size() + " " + rec.toCsvRow());

        appendToCsv(rec);
        saveCalcTable();

        gamepad1.rumble(150);
        gamepad2.rumble(150);
        lastLogStatus = String.format(Locale.US,
                "SAVED #%d: dist=%.1fin  rpm=%.0f  bat=%.2fV",
                recordedShots.size(), distIn, targetRpm, batteryV);
    }

    private void undoLastShot() {
        if (recordedShots.isEmpty()) {
            lastLogStatus = "Nothing to undo";
            return;
        }
        recordedShots.remove(recordedShots.size() - 1);
        saveCalcTable();
        Log.i("SHOOTER_TUNE", "UNDO -> now " + recordedShots.size() + " shots in table");
        lastLogStatus = "Undid last shot (" + recordedShots.size() + " saved)";
    }

    private void appendToCsv(ShotRecord rec) {
        try {
            File file = new File(CSV_PATH);
            File parent = file.getParentFile();
            if (parent != null && !parent.exists()) parent.mkdirs();

            boolean writeHeader = !file.exists() || file.length() == 0;
            try (PrintWriter out = new PrintWriter(new FileWriter(file, true))) {
                if (writeHeader) {
                    out.println("timestamp,alliance,dist_in,target_rpm,measured_rpm,shooter_power,battery_v,ta,tx,ty,tag_count,tag_ids");
                }
                out.println(rec.toCsvRow());
            }
        } catch (Exception e) {
            lastLogStatus = "CSV WRITE ERR: " + e.getMessage();
            Log.e("SHOOTER_TUNE", "CSV write failed", e);
        }
    }

    private void saveCalcTable() {
        try {
            File file = new File(TABLE_PATH);
            File parent = file.getParentFile();
            if (parent != null && !parent.exists()) parent.mkdirs();

            List<ShotRecord> sorted = new ArrayList<>(recordedShots);
            Collections.sort(sorted, new Comparator<ShotRecord>() {
                @Override
                public int compare(ShotRecord a, ShotRecord b) {
                    return Double.compare(a.distIn, b.distIn);
                }
            });

            try (PrintWriter out = new PrintWriter(new FileWriter(file, false))) {
                out.println("// Generated by ShooterTuningOpMode (sorted by distance)");
                out.println("// Format: { distance_in, target_rpm } // measured_rpm, battery_v, ta");
                out.println("public static double[][] TABLE = {");
                for (ShotRecord r : sorted) {
                    out.printf(Locale.US,
                            "    { %.1f, %.0f }, // meas=%.0f pwr=%.2f bat=%.2fV ta=%.5f (%s)%n",
                            r.distIn, r.targetRpm, r.measuredRpm, r.shooterPower, r.batteryV, r.ta, r.alliance);
                }
                out.println("};");
            }
        } catch (Exception e) {
            Log.e("SHOOTER_TUNE", "Table write failed", e);
        }
    }

    // =========================================================================
    // 3. DRIVE, LIMELIGHT, TURRET, SHOOTER
    // =========================================================================
    private void updateDrive() {
        double forward = -gamepad1.left_stick_y;
        double right   =  gamepad1.left_stick_x;
        double rotate  =  gamepad1.right_stick_x / 4.0;

        double fl = forward + right + rotate;
        double fr = forward - right - rotate;
        double bl = forward - right + rotate;
        double br = forward + right - rotate;

        double max = Math.max(1.0, Math.max(Math.abs(fl), Math.abs(fr)));
        max = Math.max(max, Math.max(Math.abs(bl), Math.abs(br)));

        if (frontLeft  != null) frontLeft.setPower(fl / max);
        if (frontRight != null) frontRight.setPower(fr / max);
        if (backLeft   != null) backLeft.setPower(bl / max);
        if (backRight  != null) backRight.setPower(br / max);
    }

    private void updateLimelight(long nowMs) {
        if (limelight == null) {
            haveTag = false;
            return;
        }
        LLResult res = limelight.getLatestResult();
        if (res == null || !res.isValid()) {
            haveTag = false;
            return;
        }
        List<LLResultTypes.FiducialResult> tags = res.getFiducialResults();
        if (tags == null || tags.isEmpty()) {
            haveTag = false;
            return;
        }

        int[] myTags = isRedAlliance ? RED_HIVE_TAGS : BLUE_HIVE_TAGS;
        double sumTx = 0, sumTy = 0, sumTa = 0;
        int count = 0;
        StringBuilder ids = new StringBuilder();

        for (LLResultTypes.FiducialResult tag : tags) {
            for (int id : myTags) {
                if (tag.getFiducialId() == id) {
                    sumTx += tag.getTargetXDegrees();
                    sumTy += tag.getTargetYDegrees();
                    sumTa += tag.getTargetArea();
                    if (count > 0) ids.append("|");
                    ids.append(id);
                    count++;
                    break;
                }
            }
        }

        if (count > 0) {
            targetTx = sumTx / count;
            targetTy = sumTy / count;
            targetTa = sumTa / count;
            tagCount = count;
            visibleTagIds = ids.toString();
            lastTagSeenMs = nowMs;
            haveTag = true;
        } else {
            haveTag = false;
            tagCount = 0;
            visibleTagIds = "none";
        }
    }

    private void updateTurret(long nowMs) {
        boolean dLeft  = gamepad1.dpad_left  || gamepad2.dpad_left;
        boolean dRight = gamepad1.dpad_right || gamepad2.dpad_right;
        boolean freshTag = haveTag && (nowMs - lastTagSeenMs) < TAG_STALE_MS;

        double leftPos = TURRET_STOP;
        if (dLeft) {
            leftPos = TURRET_LEFT;
        } else if (dRight) {
            leftPos = TURRET_RIGHT;
        } else if (freshTag && Math.abs(targetTx) > AIM_DEADBAND_DEG) {
            double turnPower = Range.clip(AIM_DIR * AIM_KP * targetTx, -AIM_MAX_POWER, AIM_MAX_POWER);
            leftPos = 0.50 + 0.50 * turnPower;
        }

        double rightPos = TURRET_MIRROR_RIGHT ? (1.0 - leftPos) : leftPos;
        if (turretServoLeft  != null) turretServoLeft.setPosition(leftPos);
        if (turretServoRight != null) turretServoRight.setPosition(rightPos);
    }

    private void updateShooterAndIntake(double dt, long nowMs) {
        boolean flush  = gamepad1.right_bumper || gamepad2.right_bumper;
        boolean shoot  = gamepad1.right_trigger > 0.1 || gamepad2.right_trigger > 0.1;
        boolean intake = gamepad1.left_trigger  > 0.1 || gamepad2.left_trigger  > 0.1;

        double wheelRpm = getFlywheelRpm();

        if (flush) {
            setBlocker(BLOCKER_OPEN);
            setShooterPower(SHOOTER_REVERSE_POWER);
            setIntake(INTAKE_FIRST_OUT, INTAKE_SECOND_OUT);
            resetShooterState();
        } else if (shoot) {
            checkEncoderHealth(wheelRpm, nowMs);
            double power = computeShooterPower(targetRpm, wheelRpm, dt);
            lastShooterPower = power;
            lastShotRpm = wheelRpm;
            lastShotPower = power;
            setShooterPower(power);

            boolean speedReady = !WAIT_FOR_READY_TO_FEED || !encoderWorking || isShooterReady(wheelRpm, targetRpm, nowMs);
            if (speedReady) {
                setBlocker(BLOCKER_OPEN);
                setIntake(INTAKE_FIRST_IN, INTAKE_SECOND_IN);
            } else {
                setBlocker(BLOCKER_CLOSED);
                setIntake(0, 0);
            }
        } else if (intake) {
            setBlocker(BLOCKER_CLOSED);
            setShooterPower(0);
            setIntake(INTAKE_FIRST_IN, 0);
            resetShooterState();
        } else {
            setBlocker(BLOCKER_CLOSED);
            setShooterPower(0);
            setIntake(0, 0);
            resetShooterState();
        }
    }

    private void updateTelemetry(long nowMs) {
        boolean freshTag = haveTag && (nowMs - lastTagSeenMs) < TAG_STALE_MS;
        double distIn = (freshTag && targetTa > 0) ? ShooterCalc.distanceFromArea(targetTa) : -1;

        telemetry.addData("Alliance (Y)", isRedAlliance ? "RED" : "BLUE");
        telemetry.addData("Target RPM (D-pad U/D)", "%.0f", targetRpm);
        telemetry.addData("Live RPM", "%.0f  (ready=%s%s)",
                getFlywheelRpm(), gateOpen, boostActive ? " BOOST" : "");
        telemetry.addData("Battery", "%.2f V", getBatteryVoltage());
        telemetry.addData("Limelight", freshTag
                ? String.format(Locale.US, "dist=%.1fin  tx=%.1f  ta=%.5f  tags=%s", distIn, targetTx, targetTa, visibleTagIds)
                : "NO TAG");
        telemetry.addData("Log (A=save, X=undo)", lastLogStatus);
        telemetry.addData("Saved Shots", recordedShots.size());

        // Show last 3 recorded shots right on the Driver Station
        int start = Math.max(0, recordedShots.size() - 3);
        for (int i = start; i < recordedShots.size(); i++) {
            ShotRecord r = recordedShots.get(i);
            telemetry.addData("  #" + (i + 1), String.format(Locale.US,
                    "%.1fin -> %.0f RPM (meas %.0f, %.2fV)",
                    r.distIn, r.targetRpm, r.measuredRpm, r.batteryV));
        }
        telemetry.update();
    }

    // =========================================================================
    // HELPERS
    // =========================================================================
    private double getBatteryVoltage() {
        return (batterySensor != null) ? batterySensor.getVoltage() : 0.0;
    }

    private double getFlywheelRpm() {
        double ticksPerSec = 0;
        if (shootLeft != null) ticksPerSec = Math.abs(shootLeft.getVelocity());
        if (ticksPerSec < 1.0 && shootRight != null) ticksPerSec = Math.abs(shootRight.getVelocity());
        return (ticksPerSec / SHOOTER_MOTOR_CPR) * 60.0 * SHOOTER_WHEEL_PER_MOTOR;
    }

    private double computeShooterPower(double target, double currentRpm, double dt) {
        double ff = Range.clip(target / SHOOTER_RPM_AT_FULL_POWER, 0.0, 1.0);
        if (!encoderWorking) {
            boostActive = false;
            return ff;
        }

        double rawRate = (currentRpm - lastRpm) / dt;
        rpmRate = rpmRate * 0.9 + Range.clip(rawRate, -4000, 4000) * 0.1;
        lastRpm = currentRpm;

        double error = target - currentRpm;
        if (error > SPINUP_BOOST_RPM && (currentRpm + rpmRate * BOOST_LEAD_S) < target) {
            boostActive = true;
            return 1.0;
        }

        boostActive = false;
        rpmIntegral = Range.clip(rpmIntegral + error * dt, -RPM_INTEGRAL_MAX, RPM_INTEGRAL_MAX);
        return Range.clip(ff + (RPM_P * error) + (RPM_I * rpmIntegral) - (RPM_D * rpmRate), 0.0, 1.0);
    }

    private boolean isShooterReady(double currentRpm, double target, long nowMs) {
        double err = currentRpm - target;
        if (gateOpen) {
            if (err < -(READY_LOW_RPM + GATE_HYST_RPM) || err > (READY_HIGH_RPM + GATE_HYST_RPM)) {
                gateOpen = false;
            }
        } else if (err >= -READY_LOW_RPM && err <= READY_HIGH_RPM && rpmRate <= MAX_RISE_RPM_S) {
            gateOpen = true;
            gateOpenSinceMs = nowMs;
        }
        return gateOpen && (nowMs - gateOpenSinceMs >= READY_HOLD_MS);
    }

    private void checkEncoderHealth(double currentRpm, long nowMs) {
        if (currentRpm < 30) {
            if (zeroRpmSinceMs == 0) zeroRpmSinceMs = nowMs;
            else if (nowMs - zeroRpmSinceMs > 1000) encoderWorking = false;
        } else {
            zeroRpmSinceMs = 0;
            encoderWorking = true;
        }
    }

    private void resetShooterState() {
        rpmIntegral = 0;
        boostActive = false;
        gateOpen = false;
        gateOpenSinceMs = 0;
        zeroRpmSinceMs = 0;
        lastShooterPower = 0;
    }

    private void setShooterPower(double power) {
        if (shootLeft  != null) shootLeft.setPower(power);
        if (shootRight != null) shootRight.setPower(power);
    }

    private void setIntake(double firstPower, double finalPower) {
        if (intakeFirst != null) intakeFirst.setPower(firstPower);
        if (intakeFinal != null) intakeFinal.setPower(finalPower);
    }

    private void setBlocker(double pos) {
        if (intakeBlocker != null) intakeBlocker.setPosition(pos);
    }

    private DcMotor getMotor(String primary, String fallback) {
        try { return hardwareMap.get(DcMotor.class, primary); }
        catch (Exception e) {
            try { return hardwareMap.get(DcMotor.class, fallback); }
            catch (Exception e2) { return null; }
        }
    }

    private DcMotorEx getMotorEx(String primary, String fallback) {
        try { return hardwareMap.get(DcMotorEx.class, primary); }
        catch (Exception e) {
            try { return hardwareMap.get(DcMotorEx.class, fallback); }
            catch (Exception e2) { return null; }
        }
    }

    private Servo getServo(String primary, String fallback) {
        try { return hardwareMap.get(Servo.class, primary); }
        catch (Exception e) {
            try { return hardwareMap.get(Servo.class, fallback); }
            catch (Exception e2) { return null; }
        }
    }
}
