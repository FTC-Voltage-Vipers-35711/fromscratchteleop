package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import java.util.ArrayList;
import java.util.List;

/**
 * Autonomous base for the new FTC 35711 robot (meet2FinalTeleop.xml).
 *
 * Design rules (matching SimpleCompTeleOp):
 *   - ZERO turret movement: turret servos are never touched or commanded in Init/Start/Loop/Stop.
 *   - Flower (flowerServo, CR): auto-opens 500ms on Init, then stops at 0.50; steps can drop/raise it.
 *   - Blocker (intakeBlocker): CLOSED (0.310) on Init/Spinup/Drive/Intake, OPEN (0.630) when firing
 *     (with per-port PWM disable 350ms after OPEN so it never buzzes).
 *   - Two-stage intake: stage 1 (intakeMotor) @ -0.80, final stage (intakeMotor2) @ 0.22 during
 *     shooting; stage 1 @ -1.0 (final stage OFF, blocker CLOSED) while intaking during drive/wait.
 *   - Shooter: verified 4-step sequence (SPINUP -> HOLD_RPM -> OPEN_BLOCKER -> FIRE) using
 *     SimpleCompTeleOp's 0.9s bang-bang + 12V-compensated FF + PID + ShooterCalc.TABLE.
 *   - Supports either a custom step sequence via buildSteps() (e.g. 2-Tip Auto) or simple
 *     shoot-then-drive waypoints().
 */
public abstract class NewRobotAutoBase extends OpMode {

    // =========================================================================
    // STEP SEQUENCER API
    // =========================================================================
    protected enum StepType { DRIVE, SHOOT, WAIT_TAG_AND_SHOOT, FLOWER_DOWN, FLOWER_UP, WAIT }

    protected static final class Step {
        final StepType type;
        final String label;
        final double x, y, headingDeg;
        final double maxPower;
        final double durationS;
        final double waitTagS;
        final boolean intakeOn;
        final boolean flushOn;

        private Step(StepType type, String label, double x, double y, double headingDeg,
                     double maxPower, double durationS, double waitTagS, boolean intakeOn, boolean flushOn) {
            this.type = type;
            this.label = label;
            this.x = x;
            this.y = y;
            this.headingDeg = headingDeg;
            this.maxPower = maxPower;
            this.durationS = durationS;
            this.waitTagS = waitTagS;
            this.intakeOn = intakeOn;
            this.flushOn = flushOn;
        }

        public static Step drive(String label, double x, double y, double headingDeg,
                                 double maxPower, boolean intakeOn, double timeoutS) {
            return new Step(StepType.DRIVE, label, x, y, headingDeg, maxPower, timeoutS, 0, intakeOn, false);
        }

        public static Step driveFlush(String label, double x, double y, double headingDeg,
                                      double maxPower, double timeoutS) {
            return new Step(StepType.DRIVE, label, x, y, headingDeg, maxPower, timeoutS, 0, false, true);
        }

        public static Step shoot(String label, double fireSeconds) {
            return new Step(StepType.SHOOT, label, 0, 0, 0, 0, fireSeconds, 0, false, false);
        }

        public static Step shootIfTagSeen(String label, double waitTagSeconds, double fireSeconds) {
            return new Step(StepType.WAIT_TAG_AND_SHOOT, label, 0, 0, 0, 0, fireSeconds, waitTagSeconds, false, false);
        }

        public static Step flowerDown(String label) {
            return new Step(StepType.FLOWER_DOWN, label, 0, 0, 0, 0, FLOWER_MOVE_MS / 1000.0, 0, false, false);
        }

        public static Step flowerUp(String label) {
            return new Step(StepType.FLOWER_UP, label, 0, 0, 0, 0, FLOWER_MOVE_MS / 1000.0, 0, false, false);
        }

        public static Step waitStep(String label, double seconds, boolean intakeOn) {
            return new Step(StepType.WAIT, label, 0, 0, 0, 0, seconds, 0, intakeOn, false);
        }
    }

    // =========================================================================
    // SUBCLASS CONTRACT
    // =========================================================================
    protected abstract boolean isBlue();
    protected abstract String autoName();

    /** Override to provide a full multi-step routine (2-tip auto, etc.). Return null to use waypoints(). */
    protected List<Step> buildSteps() { return null; }

    /** Starting pose {x, y, headingDeg} when using buildSteps(). Defaults to waypoints()[0]. */
    protected double[] startPoseCoords() {
        double[][] w = waypoints();
        return (w != null && w.length > 0) ? w[0] : new double[]{56, 8, 270};
    }

    /** Legacy simple waypoints {x, y, headingDeg} used if buildSteps() returns null. */
    protected double[][] waypoints() { return new double[0][0]; }

    protected boolean shootsFirst() { return true; }
    /** If > 0, waits up to this many seconds for an alliance hive AprilTag; only shoots if seen, else skips straight to driving. */
    protected double waitForTagS() { return 0.0; }
    protected double autoRpmTrim() { return 0.0; }
    protected double fireDurationS() { return FIRE_S; }
    protected double viaExtendIn() { return 0.0; }
    protected double finalExtendIn() { return 0.0; }
    protected boolean mirrorPaths() { return true; }
    protected boolean rotate180()   { return false; }
    protected boolean mirrorY()     { return false; }

    // =========================================================================
    // TUNING CONSTANTS (synced with SimpleCompTeleOp)
    // =========================================================================
    public static double FIELD_WIDTH_IN   = 144.0;
    public static double DRIVE_MAX_POWER  = 0.85;
    public static double LEG_TIMEOUT_S    = 5.0;

    // --- Flower (CR mode) ---
    public static double FLOWER_STOP    = 0.50;
    public static double FLOWER_UP      = 0.00; // OPEN / UP
    public static double FLOWER_DOWN    = 1.00; // CLOSED / DOWN (tips flowers)
    public static long   FLOWER_MOVE_MS = 500;

    // --- Blocker (positional, PWM relaxed after OPEN settles) ---
    public static double BLOCKER_OPEN      = 0.630;
    public static double BLOCKER_CLOSED    = 0.310;
    static final long    BLOCKER_SETTLE_MS = 350;

    // --- Two-stage intake ---
    static final double INTAKE_FIRST_IN        = -1.0;
    static final double INTAKE_SECOND_IN       =  1.0;
    static final double INTAKE_FIRST_OUT       =  1.0;
    static final double INTAKE_SECOND_OUT      = -1.0;
    static final double SHOOTER_REVERSE_POWER  = -0.60;
    public static double SHOOT_FEED_SCALE      = 0.60;
    public static double SHOOT_FINAL_STAGE_PWR = 0.60;

    // --- Shooter (identical 0.9s bang-bang + 12V FF + PID law from SimpleCompTeleOp) ---
    public static double DEFAULT_SHOOT_RPM         = 2200.0;
    public static double SHOOTER_MAX_RPM           = 2650.0;
    public static double SHOOTER_RPM_AT_FULL_POWER = 2680.0;
    static final double  SHOOTER_NOMINAL_VOLTS     = 12.0;
    static final double  SHOOTER_MOTOR_CPR         = 28.0;
    static final double  SHOOTER_WHEEL_PER_MOTOR   = 0.5;   // 2:1 reduction

    static final double  SPINUP_BOOST_RPM = 200.0;
    static final double  BOOST_LEAD_S     = 0.20;
    static final double  RPM_P            = 0.0005;
    static final double  RPM_I            = 0.0015;
    static final double  RPM_D            = 0.00004;
    static final double  RPM_INTEGRAL_MAX = 1500.0;

    static final double  READY_LOW_RPM    = 200.0;
    static final double  READY_HIGH_RPM   = 120.0;
    static final double  GATE_HYST_RPM    = 250.0;
    static final double  MAX_RISE_RPM_S   = 800.0;
    static final long    READY_HOLD_MS    = 120;

    // --- Shot timing (verified all balls scored!) ---
    public static double SPINUP_TIMEOUT_S     = 2.2;
    public static double RPM_HOLD_S           = 0.40;
    public static double BLOCKER_OPEN_DELAY_S = 0.35;
    public static double FIRE_S               = 2.5;

    // --- Limelight ---
    public static String LIMELIGHT_NAME = "limelight";
    public static int    PIPELINE       = 1;
    public static int[]  RED_HIVE_TAGS  = {30, 31, 32, 33, 34, 35, 36, 37};
    public static int[]  BLUE_HIVE_TAGS = {38, 39, 40, 41, 42, 43, 44, 45};
    static final long    TAG_STALE_MS   = 250;

    // =========================================================================
    // STATE & HARDWARE
    // =========================================================================
    private enum ShotPhase { WAIT_TAG, SPINUP, HOLD_RPM, OPEN_BLOCKER, FIRE }

    private Follower follower;
    private Pose startPose;
    private List<Step> steps = new ArrayList<>();
    private PathChain[] stepPaths;
    private int stepIndex = 0;
    private ShotPhase shotPhase = ShotPhase.SPINUP;
    private boolean finished = false;

    private Timer autoTimer, stepTimer, shotTimer;
    private long lastPosLogMs = 0;

    // Mechanisms (turret intentionally omitted — NEVER moved in Auto)
    private DcMotor intakeFirst, intakeFinal;
    private DcMotorEx shootLeft, shootRight;
    private Servo intakeBlocker;
    private Servo flowerServo;
    private Limelight3A limelight;
    private VoltageSensor batterySensor;

    // Flower timer
    private double flowerCmd = FLOWER_STOP;
    private long flowerStopMs = 0;
    private boolean flowerMoving = false;
    private String flowerState = "UP";

    // Blocker PWM-relax state
    private double lastBlockerTarget = Double.NaN;
    private long blockerMoveStartMs = 0;
    private boolean blockerRelaxed = false;

    // Limelight state
    private boolean haveTag = false;
    private int tagCount = 0;
    private double targetTx = 0;
    private double targetTa = 0;
    private double rangeIn = -1;
    private long lastTagSeenMs = 0;

    // Shooter closed-loop state
    private long lastLoopNs = 0;
    private double lastRpm = 0;
    private double rpmRate = 0;
    private double rpmIntegral = 0;
    private boolean boostActive = false;
    private boolean gateOpen = false;
    private long gateOpenSinceMs = 0;
    private boolean encoderWorking = true;
    private long zeroRpmSinceMs = 0;
    private double lockedTargetRpm = DEFAULT_SHOOT_RPM;

    private String state = "INIT";

    // =========================================================================
    // PATH & STEP BUILDING
    // =========================================================================
    private Pose toFieldPose(double x, double y, double headingDeg) {
        if (isBlue() && mirrorPaths()) {
            if (rotate180()) {
                return new Pose(FIELD_WIDTH_IN - x, FIELD_WIDTH_IN - y,
                        Math.toRadians(headingDeg + 180.0));
            }
            if (mirrorY()) {
                return new Pose(x, FIELD_WIDTH_IN - y, Math.toRadians(-headingDeg));
            }
            return new Pose(FIELD_WIDTH_IN - x, y, Math.toRadians(180.0 - headingDeg));
        }
        return new Pose(x, y, Math.toRadians(headingDeg));
    }

    private static double clampField(double v) {
        return Math.max(0.0, Math.min(FIELD_WIDTH_IN, v));
    }

    private static double wrapPi(double a) {
        while (a > Math.PI) a -= 2.0 * Math.PI;
        while (a <= -Math.PI) a += 2.0 * Math.PI;
        return a;
    }

    private static double shortestTarget(double from, double to) {
        return from + wrapPi(to - from);
    }

    private void compileSteps() {
        List<Step> custom = buildSteps();
        if (custom != null && !custom.isEmpty()) {
            double[] sc = startPoseCoords();
            startPose = toFieldPose(sc[0], sc[1], sc[2]);
            steps = new ArrayList<>(custom);
        } else {
            // Build steps from legacy waypoints()
            steps = new ArrayList<>();
            double[][] w = waypoints();
            if (w == null || w.length == 0) {
                startPose = new Pose(56, 8, Math.toRadians(270));
                stepPaths = new PathChain[0];
                return;
            }
            Pose[] p = new Pose[w.length];
            for (int i = 0; i < w.length; i++) {
                p[i] = toFieldPose(w[i][0], w[i][1], w[i][2]);
            }
            startPose = p[0];

            double extend = finalExtendIn();
            if (Math.abs(extend) > 0.01 && p.length >= 2) {
                Pose a = p[p.length - 2], b = p[p.length - 1];
                double dx = b.getX() - a.getX(), dy = b.getY() - a.getY();
                double len = Math.hypot(dx, dy);
                if (len > 1e-6) {
                    double e2 = Math.max(-len * 0.8, Math.min(len * 0.8, extend));
                    p[p.length - 1] = new Pose(
                            clampField(b.getX() + dx / len * e2),
                            clampField(b.getY() + dy / len * e2),
                            b.getHeading());
                }
            }

            if (shootsFirst()) {
                if (waitForTagS() > 0) {
                    steps.add(Step.shootIfTagSeen("Wait Tag + Shoot", waitForTagS(), fireDurationS()));
                } else {
                    steps.add(Step.shoot("Preload Shot", fireDurationS()));
                }
            }
            for (int i = 1; i < p.length; i++) {
                // Already mirrored in p[i], so store raw coords & bypass mirroring below.
                steps.add(Step.drive("Leg " + i, p[i].getX(), p[i].getY(),
                        Math.toDegrees(p[i].getHeading()), DRIVE_MAX_POWER, false, LEG_TIMEOUT_S));
            }
        }

        // Pre-build Pedro PathChains for every DRIVE step
        boolean customMode = (custom != null && !custom.isEmpty());
        stepPaths = new PathChain[steps.size()];
        Pose cursor = startPose;
        for (int i = 0; i < steps.size(); i++) {
            Step s = steps.get(i);
            if (s.type == StepType.DRIVE) {
                Pose targetRaw = customMode
                        ? toFieldPose(s.x, s.y, s.headingDeg)
                        : new Pose(s.x, s.y, Math.toRadians(s.headingDeg));
                double endH = shortestTarget(cursor.getHeading(), targetRaw.getHeading());
                Pose target = new Pose(targetRaw.getX(), targetRaw.getY(), endH);
                stepPaths[i] = follower.pathBuilder()
                        .addPath(new BezierLine(cursor, target))
                        .setLinearHeadingInterpolation(cursor.getHeading(), endH)
                        .build();
                cursor = target;
            }
        }
    }

    // =========================================================================
    // LIFECYCLE
    // =========================================================================
    @Override
    public void init() {
        autoTimer = new Timer();
        stepTimer = new Timer();
        shotTimer = new Timer();

        ShooterCalc.DIST_K = isBlue() ? 3.57 : ShooterCalc.DIST_K_RED;

        follower = Constants.createFollower(hardwareMap);
        compileSteps();
        follower.setStartingPose(startPose);
        follower.setMaxPower(DRIVE_MAX_POWER);

        intakeFirst = getMotor("intakeMotor", "intake_first");
        intakeFinal = getMotor("intakeMotor2", "intake_last");
        if (intakeFirst != null) intakeFirst.setDirection(DcMotorSimple.Direction.FORWARD);
        if (intakeFinal != null) intakeFinal.setDirection(DcMotorSimple.Direction.FORWARD);

        shootLeft = getMotorEx("shootLeft", "shooter_left");
        shootRight = getMotorEx("shootRight", "shooter_right");
        if (shootLeft != null) {
            shootLeft.setDirection(DcMotor.Direction.FORWARD);
            shootLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
        if (shootRight != null) {
            shootRight.setDirection(DcMotor.Direction.REVERSE);
            shootRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        // Blocker + flower ONLY — turret servos intentionally NOT touched
        intakeBlocker = getServo("intakeBlocker", "blocker");
        flowerServo = getServo("flowerServo", "servo5");

        for (VoltageSensor vs : hardwareMap.voltageSensor) {
            batterySensor = vs;
            break;
        }

        try {
            limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
            limelight.pipelineSwitch(PIPELINE);
            limelight.setPollRateHz(20);
            limelight.start();
        } catch (Exception e) {
            limelight = null;
        }

        long nowMs = System.currentTimeMillis();
        setBlocker(BLOCKER_CLOSED, nowMs);
        startFlowerMove(FLOWER_UP, "RAISING", nowMs);

        telemetry.addData("Auto", "%s (%s)", autoName(), isBlue() ? "BLUE" : "RED");
        telemetry.addData("Steps", steps.size());
        telemetry.addData("Start", "(%.1f, %.1f) @ %.0f deg",
                startPose.getX(), startPose.getY(), Math.toDegrees(startPose.getHeading()));
        telemetry.addData("Limelight", limelight != null ? "OK" : "MISSING");
        telemetry.addData("Turret", "LOCKED (not moved in Auto)");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        long nowMs = System.currentTimeMillis();
        updateFlowerTimer(nowMs);
        updateLimelight(nowMs);
        follower.update();

        Pose pose = follower.getPose();
        telemetry.addData("Auto", "%s (%s)", autoName(), isBlue() ? "BLUE" : "RED");
        telemetry.addData("Flower", flowerState);
        telemetry.addData("Pose", "x=%.1f  y=%.1f  h=%.1f deg",
                pose.getX(), pose.getY(), Math.toDegrees(pose.getHeading()));
        telemetry.addData("Limelight", haveTag
                ? String.format("tags=%d dist=%.1fin tx=%.1fdeg -> %.0f RPM",
                tagCount, rangeIn, targetTx, computeTargetRpm(nowMs))
                : String.format("no tag (fallback %.0f RPM)", DEFAULT_SHOOT_RPM));
        telemetry.update();
    }

    @Override
    public void start() {
        autoTimer.resetTimer();
        lastLoopNs = System.nanoTime();
        stepIndex = 0;
        finished = false;
        resetShooterState();
        beginCurrentStep(System.currentTimeMillis());
    }

    @Override
    public void loop() {
        long nowNs = System.nanoTime();
        double dt = (lastLoopNs == 0) ? 0.02 : Math.min((nowNs - lastLoopNs) / 1e9, 0.1);
        lastLoopNs = nowNs;
        long nowMs = System.currentTimeMillis();

        updateFlowerTimer(nowMs);
        updateLimelight(nowMs);
        follower.update();

        double wheelRpm = getFlywheelRpm();

        if (!finished && stepIndex < steps.size()) {
            Step s = steps.get(stepIndex);
            switch (s.type) {
                case SHOOT:
                case WAIT_TAG_AND_SHOOT:
                    runShootStep(s, wheelRpm, dt, nowMs);
                    break;
                case DRIVE:
                    runDriveStep(s, nowMs);
                    break;
                case FLOWER_DOWN:
                case FLOWER_UP:
                    setBlocker(BLOCKER_CLOSED, nowMs);
                    setShooterPower(0);
                    setIntake(0, 0);
                    if (!flowerMoving || stepTimer.getElapsedTimeSeconds() >= s.durationS + 0.05) {
                        advanceStep(nowMs);
                    }
                    break;
                case WAIT:
                    setBlocker(BLOCKER_CLOSED, nowMs);
                    setShooterPower(0);
                    setIntake(s.intakeOn ? INTAKE_FIRST_IN : 0, 0);
                    if (stepTimer.getElapsedTimeSeconds() >= s.durationS) {
                        advanceStep(nowMs);
                    }
                    break;
            }
        } else {
            setBlocker(BLOCKER_CLOSED, nowMs);
            setShooterPower(0);
            setIntake(0, 0);
            state = "DONE";
        }

        Pose pose = follower.getPose();
        if (nowMs - lastPosLogMs >= 500) {
            lastPosLogMs = nowMs;
            android.util.Log.i("AUTO_POS", String.format(
                    "step=%d/%d x=%.1f y=%.1f h=%.1f rpm=%.0f/%.0f tx=%.1f dist=%.1f busy=%b state=%s",
                    stepIndex + 1, steps.size(), pose.getX(), pose.getY(),
                    Math.toDegrees(pose.getHeading()), wheelRpm, lockedTargetRpm,
                    targetTx, rangeIn, follower.isBusy(), state));
        }

        telemetry.addData("Auto", "%s (%s)", autoName(), isBlue() ? "BLUE" : "RED");
        telemetry.addData("Step", "%d/%d | %s", Math.min(stepIndex + 1, steps.size()), steps.size(), state);
        telemetry.addData("Pose", "x=%.1f  y=%.1f  h=%.1f deg",
                pose.getX(), pose.getY(), Math.toDegrees(pose.getHeading()));
        telemetry.addData("Shooter", "%.0f / %.0f RPM (dist=%.1fin tx=%.1f)",
                wheelRpm, lockedTargetRpm, rangeIn, targetTx);
        telemetry.addData("Flower", flowerState);
        telemetry.addData("Time", "%.1f s", autoTimer.getElapsedTimeSeconds());
        telemetry.update();
    }

    @Override
    public void stop() {
        if (follower != null) follower.breakFollowing();
        setShooterPower(0);
        setIntake(0, 0);
        if (flowerServo != null) flowerServo.setPosition(FLOWER_STOP);
        if (limelight != null) limelight.stop();
    }

    // =========================================================================
    // STEP EXECUTION
    // =========================================================================
    private void beginCurrentStep(long nowMs) {
        if (stepIndex >= steps.size()) {
            finished = true;
            state = "DONE";
            setShooterPower(0);
            setIntake(0, 0);
            setBlocker(BLOCKER_CLOSED, nowMs);
            return;
        }
        Step s = steps.get(stepIndex);
        stepTimer.resetTimer();
        Pose pose = follower.getPose();
        android.util.Log.i("AUTO_STEP", String.format(
                "START %d/%d [%s: %s] t=%.2fs x=%.1f y=%.1f h=%.1f dist=%.1f tx=%.1f",
                stepIndex + 1, steps.size(), s.type, s.label,
                autoTimer.getElapsedTimeSeconds(), pose.getX(), pose.getY(),
                Math.toDegrees(pose.getHeading()), rangeIn, targetTx));

        switch (s.type) {
            case SHOOT:
                follower.breakFollowing();
                shotPhase = ShotPhase.SPINUP;
                shotTimer.resetTimer();
                resetShooterState();
                lockedTargetRpm = computeTargetRpm(nowMs);
                state = s.label + " [SPINUP]";
                break;

            case WAIT_TAG_AND_SHOOT:
                follower.breakFollowing();
                shotPhase = ShotPhase.WAIT_TAG;
                shotTimer.resetTimer();
                resetShooterState();
                setShooterPower(0);
                setIntake(0, 0);
                setBlocker(BLOCKER_CLOSED, nowMs);
                state = s.label + " [WAIT_TAG]";
                break;

            case DRIVE:
                if (s.flushOn) {
                    setBlocker(BLOCKER_OPEN, nowMs);
                    setShooterPower(SHOOTER_REVERSE_POWER);
                    setIntake(INTAKE_FIRST_OUT, INTAKE_SECOND_OUT);
                } else {
                    setShooterPower(0);
                    setBlocker(BLOCKER_CLOSED, nowMs);
                    setIntake(s.intakeOn ? INTAKE_FIRST_IN : 0, 0);
                }
                follower.setMaxPower(s.maxPower > 0 ? s.maxPower : DRIVE_MAX_POWER);
                follower.followPath(stepPaths[stepIndex], true);
                state = s.label + (s.flushOn ? " [FLUSH]" : (s.intakeOn ? " [INTAKE]" : ""));
                break;

            case FLOWER_DOWN:
                setBlocker(BLOCKER_CLOSED, nowMs);
                setShooterPower(0);
                setIntake(0, 0);
                startFlowerMove(FLOWER_DOWN, "LOWERING", nowMs);
                state = s.label + " [FLOWER DOWN]";
                break;

            case FLOWER_UP:
                setBlocker(BLOCKER_CLOSED, nowMs);
                setShooterPower(0);
                setIntake(0, 0);
                startFlowerMove(FLOWER_UP, "RAISING", nowMs);
                state = s.label + " [FLOWER UP]";
                break;

            case WAIT:
                setShooterPower(0);
                setBlocker(BLOCKER_CLOSED, nowMs);
                setIntake(s.intakeOn ? INTAKE_FIRST_IN : 0, 0);
                state = s.label + (s.intakeOn ? " [INTAKING]" : " [WAIT]");
                break;
        }
    }

    private void advanceStep(long nowMs) {
        stepIndex++;
        beginCurrentStep(nowMs);
    }

    private void runDriveStep(Step s, long nowMs) {
        if (s.flushOn) {
            setBlocker(BLOCKER_OPEN, nowMs);
            setShooterPower(SHOOTER_REVERSE_POWER);
            setIntake(INTAKE_FIRST_OUT, INTAKE_SECOND_OUT);
        } else {
            setBlocker(BLOCKER_CLOSED, nowMs);
            setShooterPower(0);
            setIntake(s.intakeOn ? INTAKE_FIRST_IN : 0, 0);
        }

        if (!follower.isBusy()) {
            advanceStep(nowMs);
        } else if (stepTimer.getElapsedTimeSeconds() >= s.durationS) {
            android.util.Log.i("AUTO_STEP", String.format(
                    "TIMEOUT %d/%d [%s] t=%.2fs",
                    stepIndex + 1, steps.size(), s.label, autoTimer.getElapsedTimeSeconds()));
            follower.breakFollowing();
            advanceStep(nowMs);
        }
    }

    private void runShootStep(Step s, double wheelRpm, double dt, long nowMs) {
        checkEncoderHealth(wheelRpm, nowMs);
        switch (shotPhase) {
            case WAIT_TAG: {
                setShooterPower(0);
                setIntake(0, 0);
                setBlocker(BLOCKER_CLOSED, nowMs);
                boolean freshTag = haveTag && (nowMs - lastTagSeenMs) < TAG_STALE_MS;
                if (freshTag) {
                    shotPhase = ShotPhase.SPINUP;
                    shotTimer.resetTimer();
                    resetShooterState();
                    lockedTargetRpm = computeTargetRpm(nowMs);
                    state = s.label + " [TAG SEEN -> SPINUP]";
                    android.util.Log.i("AUTO_SHOT", String.format(
                            "TAG_SEEN [%s] dist=%.1f tx=%.1f target=%.0f t=%.2fs",
                            s.label, rangeIn, targetTx, lockedTargetRpm, autoTimer.getElapsedTimeSeconds()));
                } else if (shotTimer.getElapsedTimeSeconds() >= s.waitTagS) {
                    android.util.Log.i("AUTO_SHOT", String.format(
                            "NO_TAG_TIMEOUT [%s] waited=%.1fs -> skipping shot",
                            s.label, s.waitTagS));
                    advanceStep(nowMs);
                } else {
                    state = String.format("%s [WAIT TAG %.1f/%.0fs]",
                            s.label, shotTimer.getElapsedTimeSeconds(), s.waitTagS);
                }
                break;
            }
            case SPINUP: {
                lockedTargetRpm = computeTargetRpm(nowMs);
                setShooterPower(computeShooterPower(lockedTargetRpm, wheelRpm, dt));
                setBlocker(BLOCKER_CLOSED, nowMs);
                setIntake(0, 0);

                boolean speedReady = !encoderWorking || isShooterReady(wheelRpm, lockedTargetRpm, nowMs);
                if (speedReady || shotTimer.getElapsedTimeSeconds() >= SPINUP_TIMEOUT_S) {
                    shotPhase = ShotPhase.HOLD_RPM;
                    shotTimer.resetTimer();
                    state = s.label + " [HOLD_RPM]";
                    android.util.Log.i("AUTO_SHOT", String.format(
                            "HOLD_RPM [%s] rpm=%.0f target=%.0f dist=%.1f tx=%.1f ready=%b t=%.2fs",
                            s.label, wheelRpm, lockedTargetRpm, rangeIn, targetTx,
                            speedReady, autoTimer.getElapsedTimeSeconds()));
                } else {
                    state = s.label + (boostActive ? " [BOOST]" : " [SPINUP]");
                }
                break;
            }
            case HOLD_RPM: {
                setShooterPower(computeShooterPower(lockedTargetRpm, wheelRpm, dt));
                setBlocker(BLOCKER_CLOSED, nowMs);
                setIntake(0, 0);
                if (shotTimer.getElapsedTimeSeconds() >= RPM_HOLD_S) {
                    shotPhase = ShotPhase.OPEN_BLOCKER;
                    shotTimer.resetTimer();
                    setBlocker(BLOCKER_OPEN, nowMs);
                    state = s.label + " [OPEN_BLOCKER]";
                }
                break;
            }
            case OPEN_BLOCKER: {
                setShooterPower(computeShooterPower(lockedTargetRpm, wheelRpm, dt));
                setBlocker(BLOCKER_OPEN, nowMs);
                setIntake(0, 0);
                if (shotTimer.getElapsedTimeSeconds() >= BLOCKER_OPEN_DELAY_S) {
                    shotPhase = ShotPhase.FIRE;
                    shotTimer.resetTimer();
                    state = s.label + " [FIRING]";
                    android.util.Log.i("AUTO_SHOT", String.format(
                            "FIRE [%s] rpm=%.0f target=%.0f dist=%.1f tx=%.1f t=%.2fs",
                            s.label, wheelRpm, lockedTargetRpm, rangeIn, targetTx,
                            autoTimer.getElapsedTimeSeconds()));
                }
                break;
            }
            case FIRE: {
                setShooterPower(computeShooterPower(lockedTargetRpm, wheelRpm, dt));
                setBlocker(BLOCKER_OPEN, nowMs);
                setIntake(INTAKE_FIRST_IN * SHOOT_FEED_SCALE,
                        INTAKE_SECOND_IN * SHOOT_FINAL_STAGE_PWR);
                if (shotTimer.getElapsedTimeSeconds() >= s.durationS) {
                    android.util.Log.i("AUTO_SHOT", String.format(
                            "FIRE_DONE [%s] rpm=%.0f t=%.2fs",
                            s.label, wheelRpm, autoTimer.getElapsedTimeSeconds()));
                    setShooterPower(0);
                    setIntake(0, 0);
                    setBlocker(BLOCKER_CLOSED, nowMs);
                    resetShooterState();
                    advanceStep(nowMs);
                }
                break;
            }
        }
    }

    // =========================================================================
    // LIMELIGHT + SHOOTER HELPERS (synced with SimpleCompTeleOp)
    // =========================================================================
    private void updateLimelight(long nowMs) {
        if (limelight == null) { haveTag = false; return; }
        LLResult res = limelight.getLatestResult();
        if (res == null || !res.isValid()) { haveTag = false; return; }
        List<LLResultTypes.FiducialResult> tags = res.getFiducialResults();
        if (tags == null || tags.isEmpty()) { haveTag = false; return; }

        int[] myTags = isBlue() ? BLUE_HIVE_TAGS : RED_HIVE_TAGS;
        double sumTx = 0, sumTa = 0;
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
            rangeIn = ShooterCalc.distanceFromArea(targetTa);
            lastTagSeenMs = nowMs;
            haveTag = true;
        } else {
            haveTag = false;
            tagCount = 0;
        }
    }

    private double computeTargetRpm(long nowMs) {
        boolean freshTag = haveTag && (nowMs - lastTagSeenMs) < TAG_STALE_MS;
        if (freshTag && rangeIn > 0) {
            double tableRpm = ShooterCalc.rpmForDistance(rangeIn);
            if (!Double.isNaN(tableRpm)) {
                return Range.clip(tableRpm + autoRpmTrim(), 0, SHOOTER_MAX_RPM);
            }
        }
        return Range.clip(DEFAULT_SHOOT_RPM + autoRpmTrim(), 0, SHOOTER_MAX_RPM);
    }

    private double getFlywheelRpm() {
        double ticksPerSec = 0;
        if (shootLeft != null) ticksPerSec = Math.abs(shootLeft.getVelocity());
        if (ticksPerSec < 1.0 && shootRight != null) ticksPerSec = Math.abs(shootRight.getVelocity());
        return (ticksPerSec / SHOOTER_MOTOR_CPR) * 60.0 * SHOOTER_WHEEL_PER_MOTOR;
    }

    private double computeShooterPower(double targetRpm, double currentRpm, double dt) {
        double volts = (batterySensor != null) ? batterySensor.getVoltage() : SHOOTER_NOMINAL_VOLTS;
        double vScale = (volts > 9.5) ? (SHOOTER_NOMINAL_VOLTS / volts) : 1.0;
        double ff = Range.clip((targetRpm / SHOOTER_RPM_AT_FULL_POWER) * vScale, 0.0, 1.0);

        if (!encoderWorking) { boostActive = false; return ff; }

        double rawRate = (currentRpm - lastRpm) / dt;
        rpmRate = rpmRate * 0.9 + Range.clip(rawRate, -4000, 4000) * 0.1;
        lastRpm = currentRpm;

        double error = targetRpm - currentRpm;
        if (error > SPINUP_BOOST_RPM && (currentRpm + rpmRate * BOOST_LEAD_S) < targetRpm) {
            boostActive = true;
            return 1.0;
        }

        boostActive = false;
        rpmIntegral = Range.clip(rpmIntegral + error * dt, -RPM_INTEGRAL_MAX, RPM_INTEGRAL_MAX);
        return Range.clip(ff + (RPM_P * error) + (RPM_I * rpmIntegral) - (RPM_D * rpmRate), 0.0, 1.0);
    }

    private boolean isShooterReady(double currentRpm, double targetRpm, long nowMs) {
        double err = currentRpm - targetRpm;
        if (gateOpen) {
            if (err < -(READY_LOW_RPM + GATE_HYST_RPM) || err > (READY_HIGH_RPM + GATE_HYST_RPM)) {
                gateOpen = false;
            }
        } else {
            if (err >= -READY_LOW_RPM && err <= READY_HIGH_RPM && rpmRate <= MAX_RISE_RPM_S) {
                gateOpen = true;
                gateOpenSinceMs = nowMs;
            }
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
    }

    // =========================================================================
    // MECHANISM HELPERS
    // =========================================================================
    protected void startFlowerMove(double cmd, String movingLabel, long nowMs) {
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
                flowerState = (flowerCmd == FLOWER_UP) ? "UP" : "DOWN";
                flowerCmd = FLOWER_STOP;
            }
            if (flowerServo != null) flowerServo.setPosition(flowerCmd);
        }
    }

    private void setShooterPower(double power) {
        if (shootLeft != null) shootLeft.setPower(power);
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
}
