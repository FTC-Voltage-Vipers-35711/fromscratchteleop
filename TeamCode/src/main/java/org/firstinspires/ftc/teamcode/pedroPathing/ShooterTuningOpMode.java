package org.firstinspires.ftc.teamcode.pedroPathing;

import android.util.Log;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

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
 * Shooter Distance & Battery Tuner OpMode.
 *
 * Workflow:
 *   1. Drive anywhere on the field.
 *   2. Hold LT (or RT) -> turret auto-aims, Limelight guesses RPM, shooter spins up
 *      with 0.9s bang-bang/PID law, blocker opens when ready, and both intake stages blast!
 *   3. Tap D-pad UP / DOWN to fine-tune speed (+/- 50 RPM) until shots go in cleanly.
 *   4. Press A -> saves EVERYTHING (distance, voltage, load voltage, RPM, power,
 *      spinup time, ta/tx/ty) to /sdcard/FIRST/shooter_tuning_log.csv and updates
 *      /sdcard/FIRST/shooter_calc_table.txt so we can graph distance x battery!
 *
 * Controls (Gamepad 1 drives; buttons & d-pad work on Gamepad 1 OR Gamepad 2):
 *   Left / Right Sticks Drive (100% power, 55% turn rate)
 *   LT or RT            Auto-aim + Limelight RPM guess + 0.9s spinup + open blocker + shoot
 *   LB                  Reverse intake (blocker OPEN, both intake stages out)
 *   RB                  Full Flush (blocker OPEN, shooter + both intakes REVERSE)
 *   D-pad UP / DOWN     Fine-tune shooter speed -50 (too high) / +50 (too short) RPM
 *   D-pad LEFT / RIGHT  Manual turret override
 *   A                   SAVE shot data (voltage, RPM, distance, ta/tx/ty, spinup ms)
 *   X                   UNDO last saved shot
 *   Y                   Toggle BLUE / RED alliance tags
 */
@Disabled
@TeleOp(name = "Shooter Distance Tuner", group = "9 Tuning")
public class ShooterTuningOpMode extends OpMode {

    // =========================================================================
    // TUNING CONSTANTS (matches SimpleCompTeleOp)
    // =========================================================================
    static final double DRIVE_POWER    = 1.00;
    static final double TURN_RATE      = 0.85;
    static final double STICK_DEADBAND = 0.06;

    static final double DEFAULT_RPM = 2200.0;
    static final double RPM_STEP    = 50.0;
    static final double MIN_RPM     = 800.0;
    static final double MAX_RPM     = 2650.0;

    static final double BLOCKER_OPEN      = 0.630;
    static final double BLOCKER_CLOSED    = 0.310;
    static final long   BLOCKER_SETTLE_MS = 350;

    static final double  TURRET_STOP         = 0.50;
    static final double  TURRET_LEFT         = 0.15;
    static final double  TURRET_RIGHT        = 0.85;
    static final boolean TURRET_MIRROR_RIGHT = false;

    static final double INTAKE_FIRST_IN        = -1.0;
    static final double INTAKE_SECOND_IN       =  1.0;
    static final double INTAKE_FIRST_OUT       =  1.0;
    static final double INTAKE_SECOND_OUT      = -1.0;
    public static double SHOOT_FEED_SCALE      = 0.80;
    public static double SHOOT_FINAL_STAGE_PWR = 0.18; // 18% final stage so belts stay on!

    public static boolean WAIT_FOR_READY_TO_FEED = true;

    // 0.9s Spinup parameters (voltage-compensated feedforward)
    static final double SHOOTER_RPM_AT_FULL_POWER = 2680.0;
    static final double SHOOTER_NOMINAL_VOLTS     = 12.0;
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

    // Limelight (reuses old-robot PD + slew + stall guard + any-tag fallback)
    static final int     LIMELIGHT_PIPELINE = 1;
    static final int[]   BLUE_HIVE_TAGS     = {38, 39, 40, 41, 42, 43, 44, 45};
    static final int[]   RED_HIVE_TAGS      = {30, 31, 32, 33, 34, 35, 36, 37};
    static final boolean LOCK_ANY_TAG       = true;
    static final long    ANY_FALLBACK_MS    = 1000;
    static final double  AIM_DIR            = -1.0;
    static final double  AIM_KP             = 0.008;
    static final double  AIM_KD             = 0.0025;
    static final double  AIM_DERIV_FILTER   = 0.6;
    static final double  AIM_MAX_SPEED      = 0.12;
    static final double  AIM_SLEW_PER_SEC   = 0.60;
    static final double  AIM_DEADBAND_DEG   = 2.5;
    static final double  SHOT_HOLD_DEG      = 6.0;
    static final double  SHOOT_AIM_DEG      = 6.0;
    static final long    TAG_STALE_MS       = 150;
    static final long    STALL_MS           = 600;
    static final double  STALL_IMPROVE_DEG  = 1.0;
    static final long    STALL_BACKOFF_MS   = 400;

    // Log file paths on Control Hub
    static final String CSV_PATH   = "/sdcard/FIRST/shooter_tuning_log.csv";
    static final String TABLE_PATH = "/sdcard/FIRST/shooter_calc_table.txt";

    // =========================================================================
    // RECORDED SHOT DATA (everything needed for distance x battery graphing)
    // =========================================================================
    private static class ShotRecord {
        final String timestamp, alliance, tagIds;
        final double distIn, guessedRpm, rpmTrim, targetRpm;
        final double measuredRpm, minRpmDip, shooterPower;
        final double batteryV, batteryLoadV;
        final long spinupMs;
        final double ta, tx, ty;
        final int tagCount;

        ShotRecord(String timestamp, String alliance, double distIn,
                   double guessedRpm, double rpmTrim, double targetRpm,
                   double measuredRpm, double minRpmDip, double shooterPower,
                   double batteryV, double batteryLoadV, long spinupMs,
                   double ta, double tx, double ty, int tagCount, String tagIds) {
            this.timestamp = timestamp;
            this.alliance = alliance;
            this.distIn = distIn;
            this.guessedRpm = guessedRpm;
            this.rpmTrim = rpmTrim;
            this.targetRpm = targetRpm;
            this.measuredRpm = measuredRpm;
            this.minRpmDip = minRpmDip;
            this.shooterPower = shooterPower;
            this.batteryV = batteryV;
            this.batteryLoadV = batteryLoadV;
            this.spinupMs = spinupMs;
            this.ta = ta;
            this.tx = tx;
            this.ty = ty;
            this.tagCount = tagCount;
            this.tagIds = tagIds;
        }

        String toCsvRow() {
            return String.format(Locale.US,
                    "%s,%s,%.2f,%.0f,%.0f,%.0f,%.0f,%.0f,%.3f,%.2f,%.2f,%d,%.5f,%.2f,%.2f,%d,%s",
                    timestamp, alliance, distIn, guessedRpm, rpmTrim, targetRpm,
                    measuredRpm, minRpmDip, shooterPower, batteryV, batteryLoadV,
                    spinupMs, ta, tx, ty, tagCount, tagIds);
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
    private GoBildaPinpointDriver pinpoint;

    // =========================================================================
    // STATE
    // =========================================================================
    private boolean isRedAlliance = false;
    private double guessedRpm = DEFAULT_RPM;
    private double rpmTrim = 0.0;
    private double targetRpm = DEFAULT_RPM;

    private boolean prevUp, prevDown, prevA, prevX, prevY, prevIntake;

    // Positional turret state (NEVER moves on Init! Slowly tracks AprilTags when seen)
    private double turretPos = SimpleCompTeleOp.TURRET_HOME;
    private boolean turretArmed = false;
    private boolean autoAimEnabled = true; // press B to toggle Limelight auto-aim
    private boolean prevB = false;
    private boolean haveTag = false;
    private int tagCount = 0;
    private double targetTx = 0, targetTy = 0, targetTa = 0;
    private String visibleTagIds = "none";
    private long lastTagSeenMs = 0;
    private long lastAllianceSeenMs = 0;
    private double aimLastErr = 0, aimDeriv = 0, aimOut = 0, aimBestErr = 0;
    private long aimLastImproveMs = 0, aimStallUntilMs = 0;
    private String turretStatus = "IDLE";

    // Shooter & last-shot telemetry capture
    private long lastLoopNs = 0;
    private double lastRpm = 0;
    private double rpmRate = 0;
    private double rpmIntegral = 0;
    private boolean boostActive = false;
    private boolean gateOpen = false;
    private long gateOpenSinceMs = 0;
    private boolean encoderWorking = true;
    private long zeroRpmSinceMs = 0;

    private double lastBlockerTarget = Double.NaN;
    private long blockerMoveStartMs = 0;
    private boolean blockerRelaxed = false;

    // Captured during each RT shot so pressing A right after shooting has exact numbers
    private long shotStartMs = 0;
    private long lastSpinupMs = 0;
    private boolean readyCaptured = false;
    private double lastShotRpm = 0;
    private double lastShotMinRpm = 0;
    private double lastShotPower = 0;
    private double lastShotLoadV = 0;

    private final List<ShotRecord> recordedShots = new ArrayList<>();
    private String lastLogStatus = "Press LT to aim+guess, RT to shoot, A to save";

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

        // Servos (do NOT move turret on Init!)
        intakeBlocker    = getServo("intakeBlocker",    "blocker");
        turretServoLeft  = getAxonServo("turretServoLeft",  "turret_servo_a");
        turretServoRight = getAxonServo("turretServoRight", "turret_servo_b");
        turretPos = SimpleCompTeleOp.TURRET_HOME;
        turretArmed = false;

        // Battery sensor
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

        // Pinpoint odometry computer ("pc" on Expansion Hub I2C bus 3)
        try {
            pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pc");
            pinpoint.resetPosAndIMU();
        } catch (Exception e) {
            pinpoint = null;
        }

        telemetry.addLine("Shooter Distance & Battery Tuner Ready!");
        telemetry.addData("Limelight", limelight != null ? "OK" : "NOT FOUND");
        telemetry.addData("Pinpoint (pc)", pinpoint != null ? "OK" : "NOT FOUND");
        telemetry.addLine("LT=intake+aim+guess | U/D=+-50 RPM | RT=shoot | A=save");
        telemetry.update();
    }

    @Override
    public void loop() {
        long nowNs = System.nanoTime();
        double dt = (lastLoopNs == 0) ? 0.02 : Math.min((nowNs - lastLoopNs) / 1e9, 0.1);
        lastLoopNs = nowNs;
        long nowMs = System.currentTimeMillis();

        updateDrive();
        updateLimelight(nowMs);
        handleTuningButtons(nowMs);
        updateTurret(dt, nowMs);
        updateShooterAndIntake(dt, nowMs);
        updateTelemetry(nowMs);
    }

    @Override
    public void stop() {
        if (limelight != null) limelight.stop();
    }

    // =========================================================================
    // 1. TUNING BUTTONS & LIMELIGHT AUTO-GUESS ON INTAKE
    // =========================================================================
    private void handleTuningButtons(long nowMs) {
        boolean shootTrigger = gamepad1.left_trigger > 0.1 || gamepad2.left_trigger > 0.1
                || gamepad1.right_trigger > 0.1 || gamepad2.right_trigger > 0.1;
        boolean up     = gamepad1.dpad_up   || gamepad2.dpad_up;
        boolean down   = gamepad1.dpad_down || gamepad2.dpad_down;
        boolean a      = gamepad1.a         || gamepad2.a;
        boolean x      = gamepad1.x         || gamepad2.x;
        boolean y      = gamepad1.y         || gamepad2.y;

        // When not trimmed yet, Limelight continuously guesses starting RPM for your distance
        if (shootTrigger && !prevIntake && rpmTrim == 0.0) {
            guessedRpm = guessRpmFromLimelight(nowMs);
        } else if (!shootTrigger && rpmTrim == 0.0) {
            guessedRpm = guessRpmFromLimelight(nowMs);
        }

        // D-pad Up = shot too high (-50 RPM), D-pad Down = shot too short (+50 RPM)
        if (up && !prevUp)     rpmTrim -= RPM_STEP;
        if (down && !prevDown) rpmTrim += RPM_STEP;

        targetRpm = Range.clip(guessedRpm + rpmTrim, MIN_RPM, MAX_RPM);

        if (a && !prevA) recordCurrentShot(nowMs);
        if (x && !prevX) undoLastShot();
        if (y && !prevY) {
            isRedAlliance = !isRedAlliance;
            ShooterCalc.DIST_K = isRedAlliance ? ShooterCalc.DIST_K_RED : 3.57;
        }

        boolean b      = gamepad1.b         || gamepad2.b;
        if (b && !prevB) autoAimEnabled = !autoAimEnabled;
        prevB = b;

        prevIntake = shootTrigger;
        prevUp     = up;
        prevDown   = down;
        prevA      = a;
        prevX      = x;
        prevY      = y;
    }

    private double guessRpmFromLimelight(long nowMs) {
        boolean freshTag = haveTag && (nowMs - lastTagSeenMs) < 500;
        if (freshTag && targetTa > 0) {
            double distIn = ShooterCalc.distanceFromArea(targetTa);
            double r = ShooterCalc.rpmForDistance(distIn);
            if (Double.isNaN(r)) r = ShooterCalc.rpmForDistanceBallistic(distIn);
            if (!Double.isNaN(r)) return Range.clip(r, MIN_RPM, MAX_RPM);
        }
        return DEFAULT_RPM;
    }

    // =========================================================================
    // 2. RECORDING & SAVING FULL DATASET TO CONTROL HUB
    // =========================================================================
    private void recordCurrentShot(long nowMs) {
        double liveRpm = getFlywheelRpm();
        double recRpm   = (liveRpm > 100) ? liveRpm : lastShotRpm;
        double recPower = (liveRpm > 100) ? lastShotPower : lastShotPower;
        double recLoadV = (lastShotLoadV > 1.0) ? lastShotLoadV : getBatteryVoltage();

        double batteryV = getBatteryVoltage();
        boolean freshTag = haveTag && (nowMs - lastTagSeenMs) < 500;
        double distIn = (freshTag && targetTa > 0) ? ShooterCalc.distanceFromArea(targetTa) : -1.0;

        String time = new SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).format(new Date());
        ShotRecord rec = new ShotRecord(
                time,
                isRedAlliance ? "RED" : "BLUE",
                distIn,
                guessedRpm,
                rpmTrim,
                targetRpm,
                recRpm,
                lastShotMinRpm,
                recPower,
                batteryV,
                recLoadV,
                lastSpinupMs,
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
                "SAVED #%d: %.1fin -> %.0f RPM (%.2fV / load %.2fV)",
                recordedShots.size(), distIn, targetRpm, batteryV, recLoadV);
    }

    private void undoLastShot() {
        if (recordedShots.isEmpty()) {
            lastLogStatus = "Nothing to undo";
            return;
        }
        recordedShots.remove(recordedShots.size() - 1);
        saveCalcTable();
        Log.i("SHOOTER_TUNE", "UNDO -> now " + recordedShots.size() + " shots");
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
                    out.println("timestamp,alliance,dist_in,guessed_rpm,rpm_trim,target_rpm,measured_rpm,min_rpm_dip,shooter_power,battery_v,battery_load_v,spinup_ms,ta,tx,ty,tag_count,tag_ids");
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
                out.println("public static double[][] TABLE = {");
                for (ShotRecord r : sorted) {
                    out.printf(Locale.US,
                            "    { %.1f, %.0f }, // meas=%.0f pwr=%.2f bat=%.2fV load=%.2fV spin=%dms ta=%.5f (%s)%n",
                            r.distIn, r.targetRpm, r.measuredRpm, r.shooterPower,
                            r.batteryV, r.batteryLoadV, r.spinupMs, r.ta, r.alliance);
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
        double forward = -dead(gamepad1.left_stick_y);
        double right   =  dead(gamepad1.left_stick_x);
        double rotate  =  dead(gamepad1.right_stick_x) * TURN_RATE;

        double fl = forward + right + rotate;
        double fr = forward - right - rotate;
        double bl = forward - right + rotate;
        double br = forward + right - rotate;

        double max = Math.max(1.0, Math.max(Math.abs(fl), Math.abs(fr)));
        max = Math.max(max, Math.max(Math.abs(bl), Math.abs(br)));
        double scale = DRIVE_POWER / max;

        if (frontLeft  != null) frontLeft.setPower(fl * scale);
        if (frontRight != null) frontRight.setPower(fr * scale);
        if (backLeft   != null) backLeft.setPower(bl * scale);
        if (backRight  != null) backRight.setPower(br * scale);
    }

    private double dead(double v) {
        return Math.abs(v) < STICK_DEADBAND ? 0.0 : v;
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
            lastAllianceSeenMs = nowMs;
            haveTag = true;
        } else if (LOCK_ANY_TAG && (lastAllianceSeenMs == 0 || (nowMs - lastAllianceSeenMs) > ANY_FALLBACK_MS)) {
            LLResultTypes.FiducialResult best = null;
            for (LLResultTypes.FiducialResult tag : tags) {
                if (best == null || tag.getTargetArea() > best.getTargetArea()) best = tag;
            }
            if (best != null) {
                targetTx = best.getTargetXDegrees();
                targetTy = best.getTargetYDegrees();
                targetTa = best.getTargetArea();
                tagCount = 1;
                visibleTagIds = String.valueOf(best.getFiducialId());
                lastTagSeenMs = nowMs;
                haveTag = true;
            } else {
                haveTag = false;
                tagCount = 0;
                visibleTagIds = "none";
            }
        } else {
            haveTag = false;
            tagCount = 0;
            visibleTagIds = "none";
        }
    }

    private void updateTurret(double dt, long nowMs) {
        boolean dLeft    = gamepad1.dpad_left  || gamepad2.dpad_left;
        boolean dRight   = gamepad1.dpad_right || gamepad2.dpad_right;
        boolean shooting = gamepad1.left_trigger > 0.1 || gamepad2.left_trigger > 0.1
                        || gamepad1.right_trigger > 0.1 || gamepad2.right_trigger > 0.1;
        boolean freshTag = haveTag && (nowMs - lastTagSeenMs) < TAG_STALE_MS;

        double targetSpeed = 0.0;

        if (dLeft) {
            turretArmed = true;
            targetSpeed = SimpleCompTeleOp.TURRET_SPEED;
            aimDeriv = 0;
            turretStatus = "MANUAL LEFT";
        } else if (dRight) {
            turretArmed = true;
            targetSpeed = -SimpleCompTeleOp.TURRET_SPEED;
            aimDeriv = 0;
            turretStatus = "MANUAL RIGHT";
        } else if (autoAimEnabled && freshTag) {
            turretArmed = true;
            double err = targetTx;
            double band = shooting ? SHOT_HOLD_DEG : AIM_DEADBAND_DEG;

            if (Math.abs(err) <= band) {
                aimLastErr = err;
                aimDeriv = 0;
                targetSpeed = 0.0;
                turretStatus = "LOCKED";
            } else if (aimStallUntilMs != 0 && nowMs < aimStallUntilMs) {
                targetSpeed = 0.0;
                turretStatus = "STALL BACKOFF";
            } else {
                if (Math.abs(err) < Math.abs(aimBestErr) - STALL_IMPROVE_DEG
                        || Math.signum(err) != Math.signum(aimBestErr)) {
                    aimBestErr = err;
                    aimLastImproveMs = nowMs;
                } else if (aimLastImproveMs != 0 && (nowMs - aimLastImproveMs) > STALL_MS) {
                    aimStallUntilMs = nowMs + STALL_BACKOFF_MS;
                    aimLastImproveMs = nowMs;
                    aimBestErr = err;
                    aimDeriv = 0;
                    targetSpeed = 0.0;
                    turretStatus = "STALL BACKOFF";
                }

                if (nowMs >= aimStallUntilMs) {
                    double rawDeriv = (err - aimLastErr) / dt;
                    aimDeriv = AIM_DERIV_FILTER * aimDeriv + (1.0 - AIM_DERIV_FILTER) * rawDeriv;
                    aimLastErr = err;
                    targetSpeed = Range.clip(AIM_DIR * (AIM_KP * err + AIM_KD * aimDeriv),
                            -AIM_MAX_SPEED, AIM_MAX_SPEED);
                    turretStatus = "TRACKING";
                }
            }
        } else {
            aimDeriv = 0;
            turretStatus = turretArmed ? "HOLD" : "IDLE";
        }

        double maxDelta = AIM_SLEW_PER_SEC * dt;
        aimOut += Range.clip(targetSpeed - aimOut, -maxDelta, maxDelta);

        if (turretArmed) {
            turretPos = Range.clip(turretPos + aimOut * dt, SimpleCompTeleOp.TURRET_MIN, SimpleCompTeleOp.TURRET_MAX);
            writeTurret(turretPos);
        }
    }

    private void writeTurret(double pos) {
        double rightPos = SimpleCompTeleOp.TURRET_MIRROR_RIGHT ? (1.0 - pos) : pos;
        if (turretServoLeft  != null) turretServoLeft.setPosition(pos);
        if (turretServoRight != null) turretServoRight.setPosition(rightPos);
    }

    private void updateShooterAndIntake(double dt, long nowMs) {
        boolean flush         = gamepad1.right_bumper || gamepad2.right_bumper;
        boolean shoot         = gamepad1.left_trigger > 0.1 || gamepad2.left_trigger > 0.1
                             || gamepad1.right_trigger > 0.1 || gamepad2.right_trigger > 0.1;
        boolean intakeReverse = gamepad1.left_bumper  || gamepad2.left_bumper;

        double wheelRpm = getFlywheelRpm();

        if (flush) {
            setBlocker(BLOCKER_OPEN, nowMs);
            setShooterPower(SHOOTER_REVERSE_POWER);
            setIntake(INTAKE_FIRST_OUT, INTAKE_SECOND_OUT);
            resetShooterState();
        } else if (shoot) {
            if (shotStartMs == 0) {
                shotStartMs = nowMs;
                readyCaptured = false;
                lastShotMinRpm = Double.MAX_VALUE;
            }

            checkEncoderHealth(wheelRpm, nowMs);
            double power = computeShooterPower(targetRpm, wheelRpm, dt);
            setShooterPower(power);

            lastShotRpm = wheelRpm;
            lastShotPower = power;
            lastShotLoadV = getBatteryVoltage();

            boolean speedReady = !WAIT_FOR_READY_TO_FEED || !encoderWorking || isShooterReady(wheelRpm, targetRpm, nowMs);
            boolean aimReady   = !WAIT_FOR_READY_TO_FEED || isTurretLinedUp(nowMs);

            if (speedReady && aimReady) {
                if (!readyCaptured) {
                    readyCaptured = true;
                    lastSpinupMs = nowMs - shotStartMs;
                }
                if (wheelRpm < lastShotMinRpm) lastShotMinRpm = wheelRpm;
                setBlocker(BLOCKER_OPEN, nowMs);
                setIntake(INTAKE_FIRST_IN * SHOOT_FEED_SCALE, INTAKE_SECOND_IN * SHOOT_FINAL_STAGE_PWR);
            } else {
                setBlocker(BLOCKER_CLOSED, nowMs);
                setIntake(0, 0);
            }
        } else if (intakeReverse) {
            setBlocker(BLOCKER_OPEN, nowMs);
            setShooterPower(0);
            setIntake(INTAKE_FIRST_OUT, INTAKE_SECOND_OUT);
            resetShooterState();
        } else {
            setBlocker(BLOCKER_CLOSED, nowMs);
            setShooterPower(0);
            setIntake(0, 0);
            resetShooterState();
        }
    }

    private void updateTelemetry(long nowMs) {
        boolean freshTag = haveTag && (nowMs - lastTagSeenMs) < TAG_STALE_MS;
        double distIn = (freshTag && targetTa > 0) ? ShooterCalc.distanceFromArea(targetTa) : -1;

        telemetry.addData("Alliance (Y)", isRedAlliance ? "RED" : "BLUE");
        telemetry.addData("Target RPM", "%.0f  (guess=%.0f  trim=%+.0f)", targetRpm, guessedRpm, rpmTrim);
        telemetry.addData("Live RPM", "%.0f  (ready=%s%s  spin=%dms)",
                getFlywheelRpm(), gateOpen, boostActive ? " BOOST" : "", lastSpinupMs);
        telemetry.addData("Battery", "%.2f V  (last load=%.2f V)", getBatteryVoltage(), lastShotLoadV);
        telemetry.addData("Turret / LL", freshTag
                ? String.format(Locale.US, "%s | dist=%.1fin tx=%.1f ta=%.5f", turretStatus, distIn, targetTx, targetTa)
                : turretStatus + " | NO TAG");
        if (pinpoint == null) {
            telemetry.addData("Pinpoint (pc)", "NOT FOUND");
        } else {
            try {
                pinpoint.update();
                telemetry.addData("Pinpoint (pc)", "x=%.1fin  y=%.1fin  hdg=%.1fdeg [%s]",
                        pinpoint.getPosX(DistanceUnit.INCH),
                        pinpoint.getPosY(DistanceUnit.INCH),
                        pinpoint.getHeading(AngleUnit.DEGREES),
                        pinpoint.getDeviceStatus());
            } catch (Exception e) {
                telemetry.addData("Pinpoint (pc)", "ERR: " + e.getMessage());
            }
        }
        telemetry.addData("Log (A=save, X=undo)", lastLogStatus);
        telemetry.addData("Saved Shots", recordedShots.size());

        int start = Math.max(0, recordedShots.size() - 3);
        for (int i = start; i < recordedShots.size(); i++) {
            ShotRecord r = recordedShots.get(i);
            telemetry.addData("  #" + (i + 1), String.format(Locale.US,
                    "%.1fin -> %.0f RPM (meas %.0f, %.2fV)",
                    r.distIn, r.targetRpm, r.measuredRpm, r.batteryLoadV));
        }
        telemetry.update();
    }

    // =========================================================================
    // HELPERS
    // =========================================================================
    private boolean isTurretLinedUp(long nowMs) {
        if (!autoAimEnabled || limelight == null) return true;
        boolean freshTag = haveTag && (nowMs - lastTagSeenMs) < TAG_STALE_MS;
        if (!freshTag) return true;
        return Math.abs(targetTx) <= SHOOT_AIM_DEG;
    }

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
        double volts = getBatteryVoltage();
        double vScale = (volts > 9.5) ? (SHOOTER_NOMINAL_VOLTS / volts) : 1.0;
        double ff = Range.clip((target / SHOOTER_RPM_AT_FULL_POWER) * vScale, 0.0, 1.0);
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
        shotStartMs = 0;
        if (lastShotMinRpm == Double.MAX_VALUE) lastShotMinRpm = 0;
    }

    private void setShooterPower(double power) {
        if (shootLeft  != null) shootLeft.setPower(power);
        if (shootRight != null) shootRight.setPower(power);
    }

    private void setIntake(double firstPower, double finalPower) {
        if (intakeFirst != null) intakeFirst.setPower(firstPower);
        if (intakeFinal != null) intakeFinal.setPower(finalPower);
    }

    private void setBlocker(double pos, long nowMs) {
        if (intakeBlocker == null) return;
        if (Double.isNaN(lastBlockerTarget) || Math.abs(pos - lastBlockerTarget) > 1e-4) {
            lastBlockerTarget = pos;
            blockerMoveStartMs = nowMs;
            blockerRelaxed = false;
            if (intakeBlocker instanceof PwmControl) {
                try { ((PwmControl) intakeBlocker).setPwmEnable(); } catch (Exception ignored) { }
            }
            intakeBlocker.setPosition(pos);
        } else if (!blockerRelaxed && Math.abs(pos - BLOCKER_OPEN) < 1e-4
                && (nowMs - blockerMoveStartMs) >= BLOCKER_SETTLE_MS) {
            blockerRelaxed = true;
            if (intakeBlocker instanceof PwmControl) {
                try { ((PwmControl) intakeBlocker).setPwmDisable(); } catch (Exception ignored) { }
            }
        }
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

    private Servo getAxonServo(String primary, String fallback) {
        Servo s = getServo(primary, fallback);
        if (s instanceof PwmControl) {
            try { ((PwmControl) s).setPwmRange(new PwmControl.PwmRange(500, 2500)); }
            catch (Exception ignored) { }
        }
        return s;
    }
}
