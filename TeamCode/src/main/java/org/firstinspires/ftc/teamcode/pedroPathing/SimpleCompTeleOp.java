package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.List;

/**
 * Simple Competition TeleOp (Blue Alliance by default; see SimpleCompRedTeleOp for Red).
 *
 * Controls:
 *   Controller A (Gamepad 1) — Full Drive + All Mechanisms:
 *     Left Stick          Drive / strafe (100% snappy power, no slew)
 *     Right Stick X       Rotate (85% turn rate)
 *     B                   Toggle Field-Centric <-> Robot-Centric (starts Robot-Centric; press B for Field-Centric)
 *     Y                   Re-zero Field-Centric heading (current robot facing becomes forward)
 *     Left Trigger        Intake stage 1 only (pollen blocker CLOSED, final stage OFF)
 *     Left Bumper         Intake reverse (both intake stages out, blocker OPEN)
 *     Right Trigger       Auto-speed 0.9s spinup -> waits for speed + aim -> opens blocker & feeds both stages
 *     Right Bumper        Full Flush: blocker OPEN, shooter REVERSE, both intake stages REVERSE
 *     D-pad Left / Right  Turn turret left / right (overrides Limelight auto-aim)
 *     D-pad Down          Toggle flower OPEN / CLOSED (500ms, auto-opens on Init)
 *     D-pad Up            Toggle Limelight auto-aim ON / OFF
 *
 *   Controller B (Gamepad 2) — Shooting, Intake, Flower, Turret + Manual Overrides:
 *     LT / LB / RT / RB   Same intake / reverse / shoot / flush controls (clears blocker manual override)
 *     D-pad Left / Right  Turn turret left / right (overrides Limelight auto-aim)
 *     D-pad Down          Toggle flower OPEN / CLOSED (500ms timed move)
 *     D-pad Up            Toggle Limelight auto-aim ON / OFF
 *     A / B (hold)        Manual pollen blocker override: slowly move blocker OPEN (A) / CLOSED (B)
 *                         (stays where released; automatically returns to normal open/close on RT/RB/LT/LB)
 *     X / Y (hold)        Manual flower override: slowly/directly drive flower UP (X) / DOWN (Y) while held
 */
@TeleOp(name = "Simple Comp TeleOp (Blue)", group = "1 Match")
public class SimpleCompTeleOp extends OpMode {

    // =========================================================================
    // TUNING CONSTANTS (all easy to edit right here)
    // =========================================================================

    // --- Drive (snappy 100% power, 85% turn rate, no slew) ---
    public static double DRIVE_POWER    = 1.00;
    public static double TURN_RATE      = 0.85;
    public static double STICK_DEADBAND = 0.06;

    // --- Alliance (overridden to true in SimpleCompRedTeleOp) ---
    protected boolean isRedAlliance = false;

    // --- Pollen Blocker (0.630 = OPEN, 0.310 = CLOSED; relaxes PWM after 350ms when OPEN so it never buzzes) ---
    public static double BLOCKER_OPEN         = 0.630;
    public static double BLOCKER_CLOSED       = 0.310;
    public static double BLOCKER_MANUAL_SPEED = 0.35; // units/sec for gamepad2 A/B manual override
    static final long    BLOCKER_SETTLE_MS    = 350;

    // --- Turret Servos (Positional mode, slow & smooth; NEVER moves by itself on Init/Start) ---
    public static double  TURRET_HOME         = 0.500;
    public static double  TURRET_MIN          = 0.000;
    public static double  TURRET_MAX          = 1.000;
    public static double  TURRET_SPEED        = 0.12;  // slow, smooth manual turn (units/sec)
    public static boolean TURRET_MIRROR_RIGHT = false; // flip true if the 2 turret servos fight

    // --- Flower Servo (CR mode: 0.50 = stop; runs for FLOWER_MOVE_MS then stops) ---
    public static double FLOWER_STOP    = 0.50;
    public static double FLOWER_UP      = 0.00; // OPEN  (runs on Init + D-pad UP)
    public static double FLOWER_DOWN    = 1.00; // CLOSED (runs on D-pad DOWN)
    public static long   FLOWER_MOVE_MS = 500;  // half a second all the way up/down

    // --- Intake Powers (final stage aligned with first stage) ---
    static final double INTAKE_FIRST_IN         = -1.0;
    static final double INTAKE_SECOND_IN        =  1.0;
    static final double INTAKE_FIRST_OUT        =  1.0;
    static final double INTAKE_SECOND_OUT       = -1.0;
    public static double SHOOT_FEED_SCALE       = 0.55; // stage 1 at 55% during shooting for flywheel recovery
    public static double SHOOT_FINAL_STAGE_PWR  = 0.55; // final stage at 55% during shooting for flywheel recovery

    // Holds blocker closed & intake off until shooter RPM + turret aim are ready (0.9s spinup law)
    public static boolean WAIT_FOR_READY_TO_FEED = true;

    // --- Shooter 0.9s Spinup (2:1 gearing, Bang-Bang Boost + Voltage-Comp FF + PID) ---
    static final double DEFAULT_SHOOT_RPM         = 2200.0; // used if Limelight sees no tag
    static final double SHOOTER_MAX_RPM           = 2650.0;
    static final double SHOOTER_RPM_AT_FULL_POWER = 2680.0; // measured 2200 rpm @ 0.818 pwr (12.0V)
    static final double SHOOTER_NOMINAL_VOLTS     = 12.0;   // voltage feedforward reference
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

    // --- Limelight Hive Tracking & Old-Robot PD + Slew + Stall-Guard Aiming ---
    static final int     LIMELIGHT_PIPELINE = 1;
    static final int[]   BLUE_HIVE_TAGS     = {38, 39, 40, 41, 42, 43, 44, 45};
    static final int[]   RED_HIVE_TAGS      = {30, 31, 32, 33, 34, 35, 36, 37};
    static final boolean LOCK_ANY_TAG       = true;   // fallback to any tag if no alliance tag for 1s
    static final long    ANY_FALLBACK_MS    = 1000;
    static final double  AIM_DIR            = -1.0;   // flip sign if turret turns away from tag
    static final double  AIM_KP             = 0.008;  // proportional speed per deg
    static final double  AIM_KD             = 0.0025; // damped derivative (prevents overshoot)
    static final double  AIM_DERIV_FILTER   = 0.6;
    static final double  AIM_MAX_SPEED      = 0.12;   // slow, smooth max speed (units/sec)
    static final double  AIM_SLEW_PER_SEC   = 0.60;   // smooth ramp (no sudden steps/slams)
    static final double  AIM_DEADBAND_DEG   = 2.5;
    static final double  SHOT_HOLD_DEG      = 6.0;    // freeze aim inside this band while shooting
    static final double  AIM_OFFSET_DEG     = 0.0;
    static final double  SHOOT_AIM_DEG      = 6.0;    // turret must be within this angle to shoot
    static final long    TAG_STALE_MS       = 150;
    static final long    STALL_MS           = 600;    // back off if error doesn't improve for 600ms
    static final double  STALL_IMPROVE_DEG  = 1.0;
    static final long    STALL_BACKOFF_MS   = 400;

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
    private VoltageSensor batterySensor;
    private GoBildaPinpointDriver pinpoint;

    // =========================================================================
    // STATE
    // =========================================================================
    private boolean autoAimEnabled = true; // slowly tracks AprilTags once seen (D-pad Up toggles)
    private boolean prevDpadUp = false;

    // Field-centric drive state (Controller A: B toggles, Y re-zeroes heading; starts Robot-Centric)
    private boolean fieldCentricEnabled = false;
    private boolean prevPad1B = false;
    private boolean prevPad1Y = false;
    private double headingOffsetRad = 0.0;
    private double currentHeadingRad = 0.0;
    private boolean pinpointOk = false;

    // Flower timed open/close & manual override state (no blocking sleep!)
    private double flowerCmd = FLOWER_STOP;
    private long flowerStopMs = 0;
    private boolean flowerMoving = false;
    private boolean flowerManualActive = false;
    private boolean flowerIsOpen = true; // starts OPEN on Init; D-pad Down toggles OPEN <-> CLOSED
    private String flowerState = "OPEN";
    private boolean prevDpadDown = false;

    // Limelight & turret positional state (with old-robot PD + slew + stall guard)
    private double turretPos = TURRET_HOME;
    private boolean turretArmed = false; // stays completely still until you press D-pad L/R or Limelight sees a tag
    private boolean haveTag = false;
    private int tagCount = 0;
    private double targetTx = 0;
    private double targetTa = 0;
    private long lastTagSeenMs = 0;
    private long lastAllianceSeenMs = 0;
    private double aimLastErr = 0, aimDeriv = 0, aimOut = 0, aimBestErr = 0;
    private long aimLastImproveMs = 0, aimStallUntilMs = 0;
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

    // Blocker settle timer + gamepad2 A/B manual override
    private double lastBlockerTarget = Double.NaN;
    private long blockerMoveStartMs = 0;
    private boolean blockerRelaxed = false;
    private boolean blockerManualOverride = false;
    private double blockerManualPos = BLOCKER_CLOSED;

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
        turretServoLeft  = getAxonServo("turretServoLeft",  "turret_servo_a");
        turretServoRight = getAxonServo("turretServoRight", "turret_servo_b");
        flowerServo      = getServo("flowerServo",      "servo5");

        // Battery voltage sensor (for voltage-compensated feedforward)
        for (VoltageSensor vs : hardwareMap.voltageSensor) {
            batterySensor = vs;
            break;
        }

        // Limelight (won't crash if unplugged)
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

        // On Init: do NOT move turret! Only run flower UP for 0.5s (OPEN)
        turretPos = TURRET_HOME;
        turretArmed = false;
        flowerIsOpen = true;
        startFlowerMove(FLOWER_UP, "OPENING", System.currentTimeMillis());

        telemetry.addLine((isRedAlliance ? "RED" : "BLUE") + " Simple Comp TeleOp Ready");
        telemetry.addData("Limelight", limelight != null ? "OK" : "NOT FOUND");
        telemetry.addData("Pinpoint (pc)", pinpoint != null ? "OK" : "NOT FOUND");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        updateFlowerTimer(System.currentTimeMillis());
        telemetry.addData("Flower", "%s (cmd=%.2f up=%b dn=%b)",
                flowerState, flowerCmd,
                gamepad1.dpad_up || gamepad2.dpad_up,
                gamepad1.dpad_down || gamepad2.dpad_down);
        updatePinpointTelemetry();
        telemetry.update();
    }

    @Override
    public void loop() {
        long nowNs = System.nanoTime();
        double dt = (lastLoopNs == 0) ? 0.02 : Math.min((nowNs - lastLoopNs) / 1e9, 0.1);
        lastLoopNs = nowNs;
        long nowMs = System.currentTimeMillis();

        // Toggle Limelight auto-aim with D-pad Up (either controller)
        boolean dpadUp = gamepad1.dpad_up || gamepad2.dpad_up;
        if (dpadUp && !prevDpadUp) {
            autoAimEnabled = !autoAimEnabled;
        }
        prevDpadUp = dpadUp;

        // Read Pinpoint first so field-centric drive has the freshest heading every loop
        updatePinpointTelemetry();

        // Controller A: B toggles Field-Centric <-> Robot-Centric; Y re-zeroes heading
        if (gamepad1.b && !prevPad1B) {
            fieldCentricEnabled = !fieldCentricEnabled;
        }
        prevPad1B = gamepad1.b;
        if (gamepad1.y && !prevPad1Y) {
            headingOffsetRad = currentHeadingRad;
        }
        prevPad1Y = gamepad1.y;

        updateDrive();
        updateLimelight(nowMs);
        updateTurret(dt, nowMs);
        updateFlower(nowMs);
        updateShooterAndIntake(dt, nowMs);

        boolean fcActive = fieldCentricEnabled && pinpointOk;
        telemetry.addData("Drive", fcActive
                ? String.format("FIELD-CENTRIC (hdg=%.1f deg | B=toggle Y=zero)",
                Math.toDegrees(currentHeadingRad - headingOffsetRad))
                : "ROBOT-CENTRIC (press B for Field-Centric)");
        telemetry.addData("Flower", "%s (cmd=%.2f)", flowerState, flowerCmd);
        telemetry.addData("Blocker", blockerManualOverride
                ? String.format("MANUAL %.3f (A/B)", blockerManualPos)
                : String.format("AUTO %.3f", Double.isNaN(lastBlockerTarget) ? BLOCKER_CLOSED : lastBlockerTarget));
        telemetry.addData("AutoAim", autoAimEnabled ? "ON (D-pad Up)" : "OFF (D-pad Up)");
        telemetry.update();
    }

    private void updatePinpointTelemetry() {
        if (pinpoint == null) {
            pinpointOk = false;
            telemetry.addData("Pinpoint (pc)", "NOT FOUND");
            return;
        }
        try {
            pinpoint.update();
            double x   = pinpoint.getPosX(DistanceUnit.INCH);
            double y   = pinpoint.getPosY(DistanceUnit.INCH);
            double hdg = pinpoint.getHeading(AngleUnit.DEGREES);
            currentHeadingRad = pinpoint.getHeading(AngleUnit.RADIANS);
            pinpointOk = !Double.isNaN(currentHeadingRad);
            telemetry.addData("Pinpoint (pc)", "x=%.1fin  y=%.1fin  hdg=%.1fdeg [%s]",
                    x, y, hdg, pinpoint.getDeviceStatus());
        } catch (Exception e) {
            pinpointOk = false;
            telemetry.addData("Pinpoint (pc)", "ERR: " + e.getMessage());
        }
    }

    @Override
    public void stop() {
        if (flowerServo != null) flowerServo.setPosition(FLOWER_STOP);
        if (limelight != null) limelight.stop();
    }

    // =========================================================================
    // 1. DRIVING (gamepad1 sticks — snappy 100% power; B toggles Field-Centric, Y zeroes heading)
    // =========================================================================
    private void updateDrive() {
        double forward = -dead(gamepad1.left_stick_y);
        double right   =  dead(gamepad1.left_stick_x);
        double rotate  =  dead(gamepad1.right_stick_x) * TURN_RATE;

        if (fieldCentricEnabled && pinpointOk) {
            // Rotate driver field-frame (forward, right) into robot frame by heading (CCW positive)
            double h = currentHeadingRad - headingOffsetRad;
            double cos = Math.cos(h);
            double sin = Math.sin(h);
            double rotForward = forward * cos - right * sin;
            double rotRight   = forward * sin + right * cos;
            forward = rotForward;
            right   = rotRight;
        }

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

    private double dead(double value) {
        return Math.abs(value) < STICK_DEADBAND ? 0.0 : value;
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
            lastAllianceSeenMs = nowMs;
            haveTag = true;
        } else if (LOCK_ANY_TAG && (lastAllianceSeenMs == 0 || (nowMs - lastAllianceSeenMs) > ANY_FALLBACK_MS)) {
            // Fallback to biggest visible AprilTag (from old CompetitionTeleOp)
            LLResultTypes.FiducialResult best = null;
            for (LLResultTypes.FiducialResult tag : tags) {
                if (best == null || tag.getTargetArea() > best.getTargetArea()) best = tag;
            }
            if (best != null) {
                targetTx = best.getTargetXDegrees();
                targetTa = best.getTargetArea();
                tagCount = 1;
                lastTagSeenMs = nowMs;
                haveTag = true;
            } else {
                haveTag = false;
                tagCount = 0;
            }
        } else {
            haveTag = false;
            tagCount = 0;
        }
    }

    // =========================================================================
    // 3. TURRET (Old-robot PD + slew + stall guard adapted to positional turret)
    // =========================================================================
    private void updateTurret(double dt, long nowMs) {
        boolean dLeft    = gamepad1.dpad_left  || gamepad2.dpad_left;
        boolean dRight   = gamepad1.dpad_right || gamepad2.dpad_right;
        boolean shooting = gamepad1.right_trigger > 0.1 || gamepad2.right_trigger > 0.1;
        boolean freshTag = haveTag && (nowMs - lastTagSeenMs) < TAG_STALE_MS;

        double targetSpeed = 0.0;

        if (dLeft) {
            turretArmed = true;
            targetSpeed = TURRET_SPEED; // slow smooth LEFT
            aimDeriv = 0;
            turretStatus = "MANUAL LEFT";
        } else if (dRight) {
            turretArmed = true;
            targetSpeed = -TURRET_SPEED; // slow smooth RIGHT
            aimDeriv = 0;
            turretStatus = "MANUAL RIGHT";
        } else if (autoAimEnabled && freshTag) {
            turretArmed = true;
            double err = targetTx - AIM_OFFSET_DEG;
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
                // Stall guard (from old TurretAim)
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

        // Smooth slew on velocity so turret never jerks
        double maxDelta = AIM_SLEW_PER_SEC * dt;
        aimOut += Range.clip(targetSpeed - aimOut, -maxDelta, maxDelta);

        if (turretArmed) {
            turretPos = Range.clip(turretPos + aimOut * dt, TURRET_MIN, TURRET_MAX);
            writeTurret(turretPos);
        }
    }

    private void writeTurret(double pos) {
        double rightPos = TURRET_MIRROR_RIGHT ? (1.0 - pos) : pos;
        if (turretServoLeft  != null) turretServoLeft.setPosition(pos);
        if (turretServoRight != null) turretServoRight.setPosition(rightPos);
    }

    // =========================================================================
    // 4. FLOWER MECHANISM (D-pad DOWN toggles OPEN/CLOSED; gamepad2 X/Y manual override)
    // =========================================================================
    private void updateFlower(long nowMs) {
        boolean manualUp   = gamepad2.x;
        boolean manualDown = gamepad2.y;

        if (manualUp || manualDown) {
            // Gamepad 2 X / Y manual override: drive flower continuously while held
            flowerMoving = false;
            flowerManualActive = true;
            if (manualUp) {
                flowerCmd = FLOWER_UP;
                flowerIsOpen = true;
                flowerState = "MANUAL UP (X)";
            } else {
                flowerCmd = FLOWER_DOWN;
                flowerIsOpen = false;
                flowerState = "MANUAL DOWN (Y)";
            }
            if (flowerServo != null) flowerServo.setPosition(flowerCmd);
            prevDpadDown = gamepad1.dpad_down || gamepad2.dpad_down;
            return;
        }

        if (flowerManualActive) {
            // Released X / Y override -> stop CR servo immediately
            flowerManualActive = false;
            flowerCmd = FLOWER_STOP;
            flowerState = flowerIsOpen ? "OPEN (MANUAL)" : "CLOSED (MANUAL)";
            if (flowerServo != null) flowerServo.setPosition(FLOWER_STOP);
        }

        boolean down = gamepad1.dpad_down || gamepad2.dpad_down;

        if (down && !prevDpadDown) {
            flowerIsOpen = !flowerIsOpen;
            if (flowerIsOpen) {
                startFlowerMove(FLOWER_UP, "OPENING", nowMs);
            } else {
                startFlowerMove(FLOWER_DOWN, "CLOSING", nowMs);
            }
        }
        prevDpadDown = down;

        updateFlowerTimer(nowMs);
    }

    private void startFlowerMove(double cmd, String movingLabel, long nowMs) {
        flowerCmd = cmd;
        flowerStopMs = nowMs + FLOWER_MOVE_MS;
        flowerMoving = true;
        flowerState = movingLabel;
        if (flowerServo != null) flowerServo.setPosition(flowerCmd);
    }

    private void updateFlowerTimer(long nowMs) {
        if (flowerMoving) {
            if (nowMs >= flowerStopMs) {
                flowerMoving = false;
                flowerState = (flowerCmd == FLOWER_UP) ? "OPEN" : "CLOSED";
                flowerCmd = FLOWER_STOP;
            }
            if (flowerServo != null) flowerServo.setPosition(flowerCmd);
        }
    }

    // =========================================================================
    // 5. SHOOTER, INTAKE, AND POLLEN BLOCKER
    // =========================================================================
    private void updateShooterAndIntake(double dt, long nowMs) {
        boolean flush         = gamepad1.right_bumper || gamepad2.right_bumper;
        boolean shoot         = gamepad1.right_trigger > 0.1 || gamepad2.right_trigger > 0.1;
        boolean intakeReverse = gamepad1.left_bumper  || gamepad2.left_bumper;
        boolean intake        = gamepad1.left_trigger  > 0.1 || gamepad2.left_trigger  > 0.1;

        // Gamepad 2 A/B manual pollen blocker override (slowly jogs open/closed; cleared on any action button)
        boolean blockerJogOpen  = gamepad2.a;
        boolean blockerJogClose = gamepad2.b;
        if (flush || shoot || intakeReverse || intake) {
            blockerManualOverride = false;
        } else if (blockerJogOpen || blockerJogClose) {
            if (!blockerManualOverride) {
                blockerManualPos = Double.isNaN(lastBlockerTarget) ? BLOCKER_CLOSED : lastBlockerTarget;
                blockerManualOverride = true;
            }
            double dir = blockerJogOpen ? 1.0 : -1.0;
            blockerManualPos = Range.clip(blockerManualPos + dir * BLOCKER_MANUAL_SPEED * dt, 0.0, 1.0);
            setBlockerDirect(blockerManualPos);
        }

        double wheelRpm = getFlywheelRpm();
        double targetRpm = getAutoTargetRpm(nowMs);

        if (flush) {
            // RIGHT BUMPER: open blocker, reverse shooter, reverse ALL intake stages
            setBlocker(BLOCKER_OPEN, nowMs);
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
                setBlocker(BLOCKER_OPEN, nowMs);
                setIntake(INTAKE_FIRST_IN * SHOOT_FEED_SCALE, INTAKE_SECOND_IN * SHOOT_FINAL_STAGE_PWR);
                telemetry.addData("Mode", "SHOOTING (blasting!)");
            } else {
                setBlocker(BLOCKER_CLOSED, nowMs);
                setIntake(0, 0);
                telemetry.addData("Mode", "SPINNING UP" + (boostActive ? " [BOOST]" : ""));
            }

        } else if (intakeReverse) {
            // LEFT BUMPER: blocker OPEN, reverse both intake stages, shooter off
            setBlocker(BLOCKER_OPEN, nowMs);
            setShooterPower(0);
            setIntake(INTAKE_FIRST_OUT, INTAKE_SECOND_OUT);
            resetShooterState();
            telemetry.addData("Mode", "INTAKE REVERSE (blocker open, both stages out)");

        } else if (intake) {
            // LEFT TRIGGER: blocker closed, first stage runs, final stage stays stopped
            setBlocker(BLOCKER_CLOSED, nowMs);
            setShooterPower(0);
            setIntake(INTAKE_FIRST_IN, 0);
            resetShooterState();
            telemetry.addData("Mode", "INTAKE (stage 1 only, blocker closed)");

        } else {
            // IDLE: everything off; keep blocker at manual override pos if set, else CLOSED
            if (!blockerManualOverride) {
                setBlocker(BLOCKER_CLOSED, nowMs);
            }
            setShooterPower(0);
            setIntake(0, 0);
            resetShooterState();
            telemetry.addData("Mode", blockerManualOverride ? "IDLE (blocker manual)" : "IDLE");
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
        double volts = (batterySensor != null) ? batterySensor.getVoltage() : SHOOTER_NOMINAL_VOLTS;
        double vScale = (volts > 9.5) ? (SHOOTER_NOMINAL_VOLTS / volts) : 1.0;
        double ff = Range.clip((targetRpm / SHOOTER_RPM_AT_FULL_POWER) * vScale, 0.0, 1.0);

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

    private void setBlockerDirect(double pos) {
        if (intakeBlocker == null) return;
        lastBlockerTarget = pos;
        blockerRelaxed = false;
        if (intakeBlocker instanceof PwmControl) {
            try { ((PwmControl) intakeBlocker).setPwmEnable(); } catch (Exception ignored) { }
        }
        intakeBlocker.setPosition(pos);
    }

    private void setBlocker(double pos, long nowMs) {
        if (intakeBlocker == null) return;
        // Only send a new command when target changes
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
            // Once OPEN has settled, relax PWM on this single servo port so it stops buzzing!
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
