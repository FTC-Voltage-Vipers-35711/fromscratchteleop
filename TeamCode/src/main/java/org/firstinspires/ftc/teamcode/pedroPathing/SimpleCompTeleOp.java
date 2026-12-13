package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import java.util.List;

/**
 * Simple Competition TeleOp (Blue Alliance by default; see SimpleCompRedTeleOp for Red).
 *
 * Controls (Gamepad 1 drives; buttons & d-pad work on Gamepad 1 OR Gamepad 2):
 *   Left Stick          Drive / strafe
 *   Right Stick X       Rotate
 *   Left Trigger        Intake stage 1 only (pollen blocker CLOSED, final stage OFF)
 *   Right Trigger       Auto-speed 0.9s spinup -> waits for speed + aim -> opens blocker & blasts both stages
 *   Right Bumper        Flush: blocker OPEN, shooter REVERSE, both intake stages REVERSE
 *   D-pad Left / Right  Turn turret left / right (overrides Limelight auto-aim)
 *   D-pad Up / Down     Move flower mechanism up / down
 *   Y (on pad 2)        Toggle Limelight auto-aim ON / OFF
 */
@TeleOp(name = "Simple Comp TeleOp (Blue)", group = "1 Match")
public class SimpleCompTeleOp extends OpMode {

    // =========================================================================
    // TUNING CONSTANTS (all easy to edit right here)
    // =========================================================================

    // --- Alliance (overridden to true in SimpleCompRedTeleOp) ---
    protected boolean isRedAlliance = false;

    // --- Pollen Blocker (tuned via BlockerBench: 0.630 = OPEN, 0.310 = CLOSED) ---
    public static double BLOCKER_OPEN   = 0.630;
    public static double BLOCKER_CLOSED = 0.310;

    // --- Turret Servos (Axon CR mode: 0.50 = stop, <0.50 = left, >0.50 = right) ---
    static final double  TURRET_STOP         = 0.50;
    static final double  TURRET_LEFT         = 0.15;
    static final double  TURRET_RIGHT        = 0.85;
    static final boolean TURRET_MIRROR_RIGHT = false; // flip true if the 2 turret servos fight

    // --- Flower Servo (live-updated by FlowerBench) ---
    public static double FLOWER_STOP = 0.50;
    public static double FLOWER_UP   = 0.90;
    public static double FLOWER_DOWN = 0.10;

    // --- Intake Powers (final stage flipped) ---
    static final double INTAKE_FIRST_IN   = -1.0;
    static final double INTAKE_SECOND_IN  = -1.0;
    static final double INTAKE_FIRST_OUT  =  1.0;
    static final double INTAKE_SECOND_OUT =  1.0;

    // Holds blocker closed & intake off until shooter RPM + turret aim are ready (0.9s spinup law)
    public static boolean WAIT_FOR_READY_TO_FEED = true;

    // --- Shooter 0.9s Spinup (2:1 gearing, Bang-Bang Boost + FF + PID) ---
    static final double DEFAULT_SHOOT_RPM         = 2000.0; // used if Limelight sees no tag
    static final double SHOOTER_MAX_RPM           = 2600.0;
    static final double SHOOTER_RPM_AT_FULL_POWER = 2570.0;
    static final double SHOOTER_MOTOR_CPR         = 28.0;
    static final double SHOOTER_WHEEL_PER_MOTOR   = 0.5;    // 2:1 reduction
    static final double SHOOTER_REVERSE_POWER     = -0.60;

    // Bang-bang projected-speed boost (full power until wheel will hit target in BOOST_LEAD_S)
    static final double SPINUP_BOOST_RPM = 200.0;
    static final double BOOST_LEAD_S     = 0.20;

    // PID hold after boost finishes
    static final double RPM_P            = 0.0005;
    static final double RPM_I            = 0.0015;
    static final double RPM_D            = 0.00004;
    static final double RPM_INTEGRAL_MAX = 1500.0;

    // Ready Gate (opens when wheel is in band + settled; hysteresis keeps it open during bursts)
    static final double READY_LOW_RPM  = 200.0;
    static final double READY_HIGH_RPM = 120.0;
    static final double GATE_HYST_RPM  = 250.0;
    static final double MAX_RISE_RPM_S = 800.0;
    static final long   READY_HOLD_MS  = 120;

    // --- Limelight Hive Tracking & Auto-Aim ---
    static final int    LIMELIGHT_PIPELINE = 1;
    static final int[]  BLUE_HIVE_TAGS     = {38, 39, 40, 41, 42, 43, 44, 45};
    static final int[]  RED_HIVE_TAGS      = {30, 31, 32, 33, 34, 35, 36, 37};
    static final double AIM_DIR            = -1.0;  // flip sign if turret turns away from tag
    static final double AIM_KP             = 0.025;
    static final double AIM_MAX_POWER      = 0.25;
    static final double AIM_DEADBAND_DEG   = 2.5;
    static final double AIM_OFFSET_DEG     = 0.0;
    static final double SHOOT_AIM_DEG      = 6.0;   // turret must be within this angle to shoot
    static final long   TAG_STALE_MS       = 150;

    // =========================================================================
    // HARDWARE
    // =========================================================================
    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private DcMotor intakeFirst, intakeFinal;
    private DcMotorEx shootLeft, shootRight;

    private Servo intakeBlocker;
    private Servo turretServoLeft, turretServoRight;
    private Servo flowerServo;

    private Limelight3A limelight;

    // =========================================================================
    // STATE
    // =========================================================================
    private boolean autoAimEnabled = true;
    private boolean prevPad2Y = false;

    // Limelight tracking state
    private boolean haveTag = false;
    private int tagCount = 0;
    private double targetTx = 0;
    private double targetTa = 0;
    private long lastTagSeenMs = 0;
    private String turretStatus = "IDLE";

    // Shooter 0.9s spinup + feed gate state
    private long lastLoopNs = 0;
    private double lastRpm = 0;
    private double rpmRate = 0;
    private double rpmIntegral = 0;
    private boolean boostActive = false;

    private boolean gateOpen = false;
    private long gateOpenSinceMs = 0;

    private boolean encoderWorking = true;
    private long zeroRpmSinceMs = 0;

    @Override
    public void init() {
        ShooterCalc.DIST_K = isRedAlliance ? ShooterCalc.DIST_K_RED : 3.57;

        // Drive motors (checks your IntakeShootTest names first, then NewRobot.xml names)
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

        // Intake motors
        intakeFirst = getMotor("intakeMotor",  "intake_first");
        intakeFinal = getMotor("intakeMotor2", "intake_last");
        if (intakeFirst != null) intakeFirst.setDirection(DcMotorSimple.Direction.FORWARD);
        if (intakeFinal != null) intakeFinal.setDirection(DcMotorSimple.Direction.FORWARD);

        // Shooter motors (FLOAT so flywheels coast down smoothly)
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

        // Servos (exact same Servo.setPosition style as your working code)
        intakeBlocker    = getServo("intakeBlocker",    "blocker");
        turretServoLeft  = getServo("turretServoLeft",  "turret_servo_a");
        turretServoRight = getServo("turretServoRight", "turret_servo_b");
        flowerServo      = getServo("flowerServo",      "servo5");

        // Limelight (won't crash if unplugged)
        try {
            limelight = hardwareMap.get(Limelight3A.class, "limelight");
            limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
            limelight.setPollRateHz(20);
            limelight.start();
        } catch (Exception e) {
            limelight = null;
        }

        telemetry.addLine((isRedAlliance ? "RED" : "BLUE") + " Simple Comp TeleOp Ready");
        telemetry.addData("Limelight", limelight != null ? "OK" : "NOT FOUND");
        telemetry.update();
    }

    @Override
    public void loop() {
        long nowNs = System.nanoTime();
        double dt = (lastLoopNs == 0) ? 0.02 : Math.min((nowNs - lastLoopNs) / 1e9, 0.1);
        lastLoopNs = nowNs;
        long nowMs = System.currentTimeMillis();

        // Toggle Limelight auto-aim with gamepad2 Y
        if (gamepad2.y && !prevPad2Y) {
            autoAimEnabled = !autoAimEnabled;
        }
        prevPad2Y = gamepad2.y;

        updateDrive();
        updateLimelight(nowMs);
        updateTurret(nowMs);
        updateFlower();
        updateShooterAndIntake(dt, nowMs);

        telemetry.update();
    }

    @Override
    public void stop() {
        if (limelight != null) limelight.stop();
    }

    // =========================================================================
    // 1. DRIVING (gamepad1 sticks)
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

    // =========================================================================
    // 2. LIMELIGHT HIVE-TAG TRACKING (averages visible alliance hive tags)
    // =========================================================================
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
        double sumTx = 0;
        double sumTa = 0;
        int count = 0;

        for (LLResultTypes.FiducialResult tag : tags) {
            for (int id : myTags) {
                if (tag.getFiducialId() == id) {
                    sumTx += tag.getTargetXDegrees();
                    sumTa += tag.getTargetArea();
                    count++;
                    break;
                }
            }
        }

        if (count > 0) {
            targetTx = sumTx / count;
            targetTa = sumTa / count;
            tagCount = count;
            lastTagSeenMs = nowMs;
            haveTag = true;
        } else {
            haveTag = false;
            tagCount = 0;
        }
    }

    // =========================================================================
    // 3. TURRET (d-pad left/right manual override, otherwise Limelight auto-aim)
    // =========================================================================
    private void updateTurret(long nowMs) {
        boolean dLeft  = gamepad1.dpad_left  || gamepad2.dpad_left;
        boolean dRight = gamepad1.dpad_right || gamepad2.dpad_right;
        boolean freshTag = haveTag && (nowMs - lastTagSeenMs) < TAG_STALE_MS;

        double leftPos = TURRET_STOP;

        if (dLeft) {
            leftPos = TURRET_LEFT;
            turretStatus = "MANUAL LEFT";
        } else if (dRight) {
            leftPos = TURRET_RIGHT;
            turretStatus = "MANUAL RIGHT";
        } else if (autoAimEnabled && freshTag) {
            double err = targetTx - AIM_OFFSET_DEG;
            if (Math.abs(err) <= AIM_DEADBAND_DEG) {
                leftPos = TURRET_STOP;
                turretStatus = "LOCKED";
            } else {
                double turnPower = Range.clip(AIM_DIR * AIM_KP * err, -AIM_MAX_POWER, AIM_MAX_POWER);
                leftPos = 0.50 + 0.50 * turnPower;
                turretStatus = "TRACKING";
            }
        } else {
            leftPos = TURRET_STOP;
            turretStatus = autoAimEnabled ? "NO TAG" : "AUTO-AIM OFF";
        }

        double rightPos = TURRET_MIRROR_RIGHT ? (1.0 - leftPos) : leftPos;
        if (turretServoLeft  != null) turretServoLeft.setPosition(leftPos);
        if (turretServoRight != null) turretServoRight.setPosition(rightPos);
    }

    // =========================================================================
    // 4. FLOWER MECHANISM (d-pad up / down on either gamepad)
    // =========================================================================
    private void updateFlower() {
        boolean up   = gamepad1.dpad_up   || gamepad2.dpad_up;
        boolean down = gamepad1.dpad_down || gamepad2.dpad_down;

        double pos = FLOWER_STOP;
        if (up) {
            pos = FLOWER_UP;
        } else if (down) {
            pos = FLOWER_DOWN;
        }

        if (flowerServo != null) flowerServo.setPosition(pos);
    }

    // =========================================================================
    // 5. SHOOTER, INTAKE, AND POLLEN BLOCKER
    // =========================================================================
    private void updateShooterAndIntake(double dt, long nowMs) {
        boolean flush  = gamepad1.right_bumper || gamepad2.right_bumper;
        boolean shoot  = gamepad1.right_trigger > 0.1 || gamepad2.right_trigger > 0.1;
        boolean intake = gamepad1.left_trigger  > 0.1 || gamepad2.left_trigger  > 0.1;

        double wheelRpm = getFlywheelRpm();
        double targetRpm = getAutoTargetRpm(nowMs);

        if (flush) {
            // RIGHT BUMPER: open blocker, reverse shooter, reverse ALL intake stages
            setBlocker(BLOCKER_OPEN);
            setShooterPower(SHOOTER_REVERSE_POWER);
            setIntake(INTAKE_FIRST_OUT, INTAKE_SECOND_OUT);
            resetShooterState();
            telemetry.addData("Mode", "FLUSH (all reverse)");

        } else if (shoot) {
            // RIGHT TRIGGER: 0.9s spinup -> wait for speed + turret -> open blocker & blast!
            checkEncoderHealth(wheelRpm, nowMs);
            double power = computeShooterPower(targetRpm, wheelRpm, dt);
            setShooterPower(power);

            boolean speedReady  = !WAIT_FOR_READY_TO_FEED || !encoderWorking || isShooterReady(wheelRpm, targetRpm, nowMs);
            boolean turretReady = !WAIT_FOR_READY_TO_FEED || isTurretLinedUp(nowMs);

            if (speedReady && turretReady) {
                setBlocker(BLOCKER_OPEN);
                setIntake(INTAKE_FIRST_IN, INTAKE_SECOND_IN);
                telemetry.addData("Mode", "SHOOTING (blasting!)");
            } else {
                setBlocker(BLOCKER_CLOSED);
                setIntake(0, 0);
                telemetry.addData("Mode", "SPINNING UP" + (boostActive ? " [BOOST]" : ""));
            }

        } else if (intake) {
            // LEFT TRIGGER: blocker closed, first stage runs, final stage stays stopped
            setBlocker(BLOCKER_CLOSED);
            setShooterPower(0);
            setIntake(INTAKE_FIRST_IN, 0);
            resetShooterState();
            telemetry.addData("Mode", "INTAKE (stage 1 only, blocker closed)");

        } else {
            // IDLE: everything off, blocker closed
            setBlocker(BLOCKER_CLOSED);
            setShooterPower(0);
            setIntake(0, 0);
            resetShooterState();
            telemetry.addData("Mode", "IDLE");
        }

        double distIn = (haveTag && targetTa > 0) ? ShooterCalc.distanceFromArea(targetTa) : -1;
        telemetry.addData("Shooter RPM", "%.0f / %.0f (dist=%.0fin)", wheelRpm, targetRpm, distIn);
        telemetry.addData("Turret", "%s (tags=%d tx=%.1f)", turretStatus, tagCount, targetTx);
        telemetry.addData("Ready", "speed=%s  aim=%s", gateOpen, isTurretLinedUp(nowMs));
    }

    // =========================================================================
    // SHOOTER HELPERS (Auto-range RPM + 0.9s Bang-Bang/PID Spinup + FeedGate)
    // =========================================================================
    private double getAutoTargetRpm(long nowMs) {
        boolean freshTag = haveTag && (nowMs - lastTagSeenMs) < TAG_STALE_MS;
        if (freshTag && targetTa > 0) {
            double distIn = ShooterCalc.distanceFromArea(targetTa);
            double tableRpm = ShooterCalc.rpmForDistance(distIn);
            if (!Double.isNaN(tableRpm)) {
                return Range.clip(tableRpm, 0, SHOOTER_MAX_RPM);
            }
        }
        return DEFAULT_SHOOT_RPM;
    }

    private double getFlywheelRpm() {
        double ticksPerSec = 0;
        if (shootLeft != null) ticksPerSec = Math.abs(shootLeft.getVelocity());
        if (ticksPerSec < 1.0 && shootRight != null) ticksPerSec = Math.abs(shootRight.getVelocity());
        double motorRpm = (ticksPerSec / SHOOTER_MOTOR_CPR) * 60.0;
        return motorRpm * SHOOTER_WHEEL_PER_MOTOR;
    }

    private double computeShooterPower(double targetRpm, double currentRpm, double dt) {
        double ff = Range.clip(targetRpm / SHOOTER_RPM_AT_FULL_POWER, 0.0, 1.0);

        // If encoder ever unplugs, fall back to feedforward so the robot still shoots
        if (!encoderWorking) {
            boostActive = false;
            return ff;
        }

        // Smooth acceleration (RPM per second)
        double rawRate = (currentRpm - lastRpm) / dt;
        rpmRate = rpmRate * 0.9 + Range.clip(rawRate, -4000, 4000) * 0.1;
        lastRpm = currentRpm;

        double error = targetRpm - currentRpm;

        // 1. Bang-Bang projected-speed boost: full power until wheel will hit target in BOOST_LEAD_S
        if (error > SPINUP_BOOST_RPM && (currentRpm + rpmRate * BOOST_LEAD_S) < targetRpm) {
            boostActive = true;
            return 1.0;
        }

        // 2. Feedforward + PID hold once close to target
        boostActive = false;
        rpmIntegral = Range.clip(rpmIntegral + error * dt, -RPM_INTEGRAL_MAX, RPM_INTEGRAL_MAX);
        return Range.clip(ff + (RPM_P * error) + (RPM_I * rpmIntegral) - (RPM_D * rpmRate), 0.0, 1.0);
    }

    private boolean isShooterReady(double currentRpm, double targetRpm, long nowMs) {
        double err = currentRpm - targetRpm;

        if (gateOpen) {
            // Stay open through a burst unless RPM drops/spikes outside band + hysteresis
            if (err < -(READY_LOW_RPM + GATE_HYST_RPM) || err > (READY_HIGH_RPM + GATE_HYST_RPM)) {
                gateOpen = false;
            }
        } else {
            // Open only when in band AND not still climbing fast
            if (err >= -READY_LOW_RPM && err <= READY_HIGH_RPM && rpmRate <= MAX_RISE_RPM_S) {
                gateOpen = true;
                gateOpenSinceMs = nowMs;
            }
        }

        return gateOpen && (nowMs - gateOpenSinceMs >= READY_HOLD_MS);
    }

    private boolean isTurretLinedUp(long nowMs) {
        // If auto-aim is off or Limelight isn't plugged in, trust manual driver aim
        if (!autoAimEnabled || limelight == null) return true;
        boolean freshTag = haveTag && (nowMs - lastTagSeenMs) < TAG_STALE_MS;
        if (!freshTag) return true; // allow manual shot if no tag is in view
        return Math.abs(targetTx - AIM_OFFSET_DEG) <= SHOOT_AIM_DEG;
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
    }

    // =========================================================================
    // SIMPLE HARDWARE HELPERS
    // =========================================================================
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
