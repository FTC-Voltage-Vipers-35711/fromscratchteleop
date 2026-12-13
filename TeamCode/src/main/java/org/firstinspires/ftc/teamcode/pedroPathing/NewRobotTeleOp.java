package org.firstinspires.ftc.teamcode.pedroPathing;

import android.util.Log;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.ArrayList;
import java.util.List;

/**
 * Clean-slate New Robot TeleOp (shared by NewRobotBlueTeleOp and NewRobotRedTeleOp).
 * Zero blocking sleep() calls, stick-center safety interlock on Start, everything @Configurable.
 *
 * Gamepad 1:
 *   Left stick          Drive / strafe
 *   Right stick X       Turn
 *   LT                  Intake in (first stage)
 *   LB                  Intake reverse (both stages)
 *   RT                  Shoot (2:1 flywheel FF+PID+Boost + FeedGate -> intake + blocker)
 *   RB                  Flush (reverse ALL intake stages + shooter motors)
 *   A / B               Flower timed UP / DOWN
 *   D-pad UP / DOWN     Flower manual jog UP / DOWN
 *   D-pad LEFT / RIGHT  Turret manual left / right (overrides Limelight)
 *   Y                   Flip intake direction
 *
 * Gamepad 2:
 *   D-pad LEFT / RIGHT  Turret manual left / right
 *   RB                  Toggle Limelight hive-midpoint auto-aim (OFF at start)
 *   Y                   Toggle turret MIRROR_B (if the two turret servos fight)
 *   A                   Invert flower direction
 *   X                   Flip shooter_right direction
 *
 * NewRobot.xml hardware map:
 *   EH 0-3: front_left_motor, front_right_motor, back_left_motor, back_right_motor
 *   CH 0-3: intake_last, intake_first, shooter_left (encoder), shooter_right
 *   CH servos (via 6V injector):
 *     port 0 = servo5         (injector ch 6 -> flower)
 *     port 1 = turret_servo_b (injector ch 5 -> turret B)
 *     port 2 = turret_servo_a (injector ch 4 -> turret A)
 *     port 3 = blocker        (injector ch 3 -> pollen blocker CRServo)
 *   Ethernet: limelight (172.29.0.1)
 */
@Configurable
@Disabled
@TeleOp(name = "New Robot TeleOp", group = "1 Match")
public class NewRobotTeleOp extends LinearOpMode {

    // ---- Drive ----
    public static double DRIVE_MAX = 1.00;
    public static double TURN_SCALE = 0.55;
    public static double STICK_DEADBAND = 0.10;

    // ---- Intake ----
    public static double INTAKE_IN = 1.00;
    public static double INTAKE_OUT = -0.70;
    public static double INTAKE_LAST_SIGN = -1.0;

    // ---- Shooter (2:1 geared down -> wheel RPM = 0.5 * motor RPM) ----
    public static double SHOOTER_MOTOR_CPR = 28.0;
    public static double SHOOTER_WHEEL_PER_MOTOR = 0.5;
    public static double SHOOTER_RPM_AT_FULL_POWER = 2570.0;
    public static double SHOOTER_MAX_RPM = 2600.0;
    public static double SHOOTER_TARGET_RPM = 2000.0;
    public static boolean SHOOTER_CLOSED_LOOP = true;
    public static boolean SHOOTER_USE_RANGE_TABLE = false;
    public static double SHOOTER_POWER = 1.00;
    public static double SHOOTER_REVERSE_POWER = -0.60;
    public static double SHOOTER_SIGN = -1.0;
    public static double SHOOTER_RIGHT_SIGN = 1.0;

    // 0.9s spin-up FF + PID + projected-speed boost
    public static boolean SPINUP_BOOST = true;
    public static double SPINUP_BOOST_RPM = 200.0;
    public static double BOOST_LEAD_S = 0.20;
    public static double RPM_P_GAIN = 0.0005;
    public static double RPM_I_GAIN = 0.0015;
    public static double RPM_D_GAIN = 0.00004;
    public static double RPM_INTEGRAL_MAX = 1500.0;
    public static boolean FEED_REQUIRES_READY = true;

    // ---- Turret (Axon MAX MK2 CR mode: 0.50 = stop) ----
    public static double TURRET_POWER = 0.35;
    public static boolean TURRET_INVERT = false;
    public static boolean TURRET_MIRROR_B = false;

    // ---- Limelight hive-tag midpoint tracking ----
    public enum Alliance { BLUE, RED }
    public static Alliance ALLIANCE = Alliance.BLUE;
    public static int LIMELIGHT_PIPELINE = 1;
    public static int[] BLUE_HIVE_TAGS = {38, 39, 40, 41, 42, 43, 44, 45};
    public static int[] RED_HIVE_TAGS = {30, 31, 32, 33, 34, 35, 36, 37};
    public static boolean LIMELIGHT_AIM_ENABLED = false;
    public static boolean AIM_AVERAGE_TAGS = true;
    public static double AIM_DIR = -1.0;
    public static double AIM_KP = 0.025;
    public static double AIM_MAX_POWER = 0.25;
    public static double AIM_DEADBAND_DEG = 2.5;
    public static double AIM_OFFSET_DEG = 0.0;
    public static double MAX_STALE_MS = 150.0;

    // ---- Flower (Axon MAX MK2 CR mode: 0.50 = stop) ----
    public static double FLOWER_CR_POWER = 0.80;
    public static double FLOWER_JOG_POWER = 0.45;
    public static int FLOWER_UP_MS = 800;
    public static int FLOWER_DOWN_MS = 800;
    public static double SERVO_PWM_LOW_US = 500;
    public static double SERVO_PWM_HIGH_US = 2500;
    public static boolean SERVO_INVERT = false;

    // ---- Pollen blocker (CRServo) ----
    public static double BLOCKER_POWER = 1.00;
    public static int BLOCKER_OPEN_MS = 350;
    public static int BLOCKER_CLOSE_MS = 350;
    public static boolean BLOCKER_INVERT = false;
    public static boolean BLOCKER_ENABLED = true;

    // Hardware
    private DcMotorEx fl, fr, bl, br;
    private DcMotorEx intakeFirst, intakeLast, shooterL, shooterR;
    private Servo flower, turretA, turretB;
    private CRServo blocker;
    private Limelight3A limelight;
    private final List<LynxModule> hubs = new ArrayList<>();
    private final FeedGate feedGate = new FeedGate();

    // State
    private boolean driveArmed = false;
    private int intakeSign = -1;

    private boolean encoderFeedback = true;
    private long rpmZeroSinceMs = 0, lastShooterNs = 0, lastMeasuredNs = 0;
    private double lastMeasuredRpm = 0, rpmRate = 0, rpmIntegral = 0;
    private double cmdLast = 0;
    private boolean boostActive = false;
    private long shotPressMs = 0;
    private boolean readyLogged = false;

    private boolean turretArmed = false;
    private double lastTurretPosA = Double.NaN, lastTurretPosB = Double.NaN;
    private double prevTurretDir = 0;
    private String turretState = "IDLE";

    private int[] hiveTags = BLUE_HIVE_TAGS;
    private boolean haveTag = false;
    private int tagCount = 0;
    private double tx = 0, hiveTa = 0;
    private long lastSeenMs = 0;

    private int flowerDir = 0;
    private long flowerStopMs = 0;
    private double lastFlowerCmd = Double.NaN;

    private int blockerDir = 0;
    private long blockerStopMs = 0;
    private double lastBlockerCmd = Double.NaN;
    private boolean prevFeeding = false;

    // Edge-trigger memory (no sleep() calls anywhere)
    private boolean prevP1A, prevP1B, prevP1Y;
    private boolean prevP2A, prevP2X, prevP2Y, prevP2RB;

    @Override
    public void runOpMode() {
        hiveTags = (ALLIANCE == Alliance.RED) ? RED_HIVE_TAGS : BLUE_HIVE_TAGS;
        ShooterCalc.DIST_K = (ALLIANCE == Alliance.RED) ? ShooterCalc.DIST_K_RED : 3.57;

        // 1. Drivetrain
        fl = motor("front_left_motor");
        fr = motor("front_right_motor");
        bl = motor("back_left_motor");
        br = motor("back_right_motor");

        if (fl != null) fl.setDirection(DcMotorSimple.Direction.REVERSE);
        if (fr != null) fr.setDirection(DcMotorSimple.Direction.REVERSE);
        if (bl != null) bl.setDirection(DcMotorSimple.Direction.FORWARD);
        if (br != null) br.setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotor m : new DcMotor[]{fl, fr, bl, br}) {
            if (m != null) {
                m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                m.setPower(0);
            }
        }

        // 2. Intake & Shooter
        intakeFirst = motor("intake_first");
        intakeLast = motor("intake_last");
        shooterL = motor("shooter_left");
        shooterR = motor("shooter_right");
        for (DcMotor m : new DcMotor[]{intakeFirst, intakeLast}) {
            if (m != null) {
                m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                m.setPower(0);
            }
        }
        for (DcMotor m : new DcMotor[]{shooterL, shooterR}) {
            if (m != null) {
                m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                m.setPower(0);
            }
        }

        // 3. Servos (do NOT send any position during init so nothing moves on Init/Start)
        flower = axonServo("servo5");
        turretA = axonServo("turret_servo_a");
        turretB = axonServo("turret_servo_b");
        blocker = crServo("blocker");

        // 4. Limelight
        try {
            limelight = hardwareMap.get(Limelight3A.class, "limelight");
            limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
            limelight.setPollRateHz(20);
            limelight.start();
        } catch (Exception e) {
            limelight = null;
        }

        // 5. Bulk caching (one I2C read per hub per loop)
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
            hubs.add(hub);
        }

        feedGate.reset();

        telemetry.addLine("NEW ROBOT TELEOP  " + ALLIANCE + "  BUILD 33 (CLEAN)");
        telemetry.addLine("drive=" + (fl != null && fr != null && bl != null && br != null)
                + " intake=" + (intakeFirst != null) + "/" + (intakeLast != null)
                + " shoot=" + (shooterL != null) + "/" + (shooterR != null));
        telemetry.addLine("flower=" + portOf(flower)
                + " turretA=" + portOf(turretA)
                + " turretB=" + portOf(turretB)
                + " blocker=" + portOf(blocker)
                + " LL=" + (limelight != null));
        telemetry.update();

        waitForStart();

        long prevNs = System.nanoTime();
        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            long nowNs = System.nanoTime();
            double loopMs = (nowNs - prevNs) / 1e6;
            prevNs = nowNs;
            long nowMs = System.currentTimeMillis();

            handleToggles();
            updateDrive();
            updateHiveTags(nowMs);
            boolean feedingShot = updateShooterAndIntake(nowMs);
            updateBlocker(feedingShot, nowMs);
            updateFlower(nowMs);
            updateTurret(nowMs);

            // Telemetry
            double wheelRpm = encoderMotorRpm() * SHOOTER_WHEEL_PER_MOTOR;
            telemetry.addData("status", ALLIANCE + " BUILD 33  " + String.format("%.1f ms", loopMs)
                    + (driveArmed ? "" : "  [CENTER STICKS]"));
            telemetry.addData("sticks", String.format("ly=%.2f lx=%.2f rx=%.2f",
                    gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x));
            telemetry.addData("shooter", String.format("wheel=%.0f / %.0f (cmd=%.2f%s%s)",
                    wheelRpm, SHOOTER_TARGET_RPM, cmdLast,
                    boostActive ? " BOOST" : "",
                    feedGate.isOpen() ? " READY" : ""));
            telemetry.addData("turret", String.format("%s [%s] p%d=%.2f p%d=%.2f%s",
                    turretState, LIMELIGHT_AIM_ENABLED ? "LL" : "MAN",
                    portOf(turretA), Double.isNaN(lastTurretPosA) ? -1 : lastTurretPosA,
                    portOf(turretB), Double.isNaN(lastTurretPosB) ? -1 : lastTurretPosB,
                    TURRET_MIRROR_B ? " MIR" : ""));
            telemetry.addData("limelight", limelight == null ? "NONE"
                    : haveTag ? String.format("mid(%d) tx=%.1f rng=%.0fin",
                            tagCount, tx, ShooterCalc.distanceFromArea(hiveTa))
                    : "no tag");
            telemetry.addData("flower", String.format("p%d cmd=%.2f%s",
                    portOf(flower), Double.isNaN(lastFlowerCmd) ? -1 : lastFlowerCmd,
                    SERVO_INVERT ? " INV" : ""));
            telemetry.update();
        }

        stopAll();
    }

    // ---- Subsystems ----

    private void handleToggles() {
        if (gamepad1.y && !prevP1Y) intakeSign = -intakeSign;
        if (gamepad2.a && !prevP2A) SERVO_INVERT = !SERVO_INVERT;
        if (gamepad2.x && !prevP2X) SHOOTER_RIGHT_SIGN = -SHOOTER_RIGHT_SIGN;
        if (gamepad2.y && !prevP2Y) TURRET_MIRROR_B = !TURRET_MIRROR_B;
        if (gamepad2.right_bumper && !prevP2RB) LIMELIGHT_AIM_ENABLED = !LIMELIGHT_AIM_ENABLED;

        prevP1Y = gamepad1.y;
        prevP2A = gamepad2.a;
        prevP2X = gamepad2.x;
        prevP2Y = gamepad2.y;
        prevP2RB = gamepad2.right_bumper;
    }

    private void updateDrive() {
        double f = dead(gamepad1.left_stick_y);
        double s = -dead(gamepad1.left_stick_x);
        double t = -dead(gamepad1.right_stick_x) * TURN_SCALE;

        if (!driveArmed) {
            if (f == 0 && s == 0 && t == 0) {
                driveArmed = true;
            } else {
                setDrive(0, 0, 0, 0);
                return;
            }
        }

        double denom = Math.max(Math.abs(f) + Math.abs(s) + Math.abs(t), 1.0);
        double scale = DRIVE_MAX / denom;
        setDrive((f + s + t) * scale,
                 (f - s - t) * scale,
                 (f - s + t) * scale,
                 (f + s - t) * scale);
    }

    private void setDrive(double pFL, double pFR, double pBL, double pBR) {
        if (fl != null) fl.setPower(pFL);
        if (fr != null) fr.setPower(pFR);
        if (bl != null) bl.setPower(pBL);
        if (br != null) br.setPower(pBR);
    }

    private boolean updateShooterAndIntake(long nowMs) {
        boolean flush = gamepad1.right_bumper;
        boolean shoot = !flush && gamepad1.right_trigger > 0.1;

        double targetRpm = SHOOTER_TARGET_RPM;
        if (SHOOTER_USE_RANGE_TABLE && hiveTa > 0) {
            double r = ShooterCalc.rpmForDistance(ShooterCalc.distanceFromArea(hiveTa));
            if (!Double.isNaN(r)) targetRpm = r;
        }
        targetRpm = clamp(targetRpm, 0, SHOOTER_MAX_RPM);

        double wheelRpm = encoderMotorRpm() * SHOOTER_WHEEL_PER_MOTOR;
        boolean feedReady = false;

        if (flush) {
            applyShooterPower(SHOOTER_REVERSE_POWER);
            resetShooterState();
            cmdLast = SHOOTER_REVERSE_POWER;
        } else if (shoot) {
            if (shotPressMs == 0) {
                shotPressMs = nowMs;
                readyLogged = false;
            }
            if (SHOOTER_CLOSED_LOOP) {
                updateEncoderHealth(targetRpm, wheelRpm, nowMs);
                double cmd = computeShooterCmd(targetRpm, wheelRpm);
                applyShooterPower(cmd);
                boolean gateOpen = feedGate.update(wheelRpm, targetRpm, rpmRate, nowMs);
                feedReady = !FEED_REQUIRES_READY || !encoderFeedback || gateOpen;
            } else {
                cmdLast = clamp(SHOOTER_POWER, 0, 1);
                applyShooterPower(cmdLast);
                feedReady = true;
            }
            if (feedReady && !readyLogged) {
                readyLogged = true;
                gamepad1.rumble(120);
                Log.i("SHOT_TIMING", String.format("READY press_to_ready=%d ms wheel=%.0f target=%.0f",
                        nowMs - shotPressMs, wheelRpm, targetRpm));
            }
        } else {
            applyShooterPower(0);
            resetShooterState();
        }

        // Intake
        double firstCmd = 0, lastCmd = 0;
        boolean feedingShot = shoot && feedReady;
        if (flush || gamepad1.left_bumper) {
            firstCmd = INTAKE_OUT * intakeSign;
            lastCmd = INTAKE_OUT * intakeSign;
        } else if (feedingShot) {
            firstCmd = INTAKE_IN * intakeSign;
            lastCmd = INTAKE_IN * intakeSign;
        } else if (gamepad1.left_trigger > 0.1) {
            firstCmd = INTAKE_IN * intakeSign;
        }
        if (intakeFirst != null) intakeFirst.setPower(firstCmd);
        if (intakeLast != null) intakeLast.setPower(lastCmd * INTAKE_LAST_SIGN);

        return feedingShot;
    }

    private void resetShooterState() {
        rpmIntegral = 0;
        boostActive = false;
        cmdLast = 0;
        shotPressMs = 0;
        readyLogged = false;
        feedGate.reset();
    }

    private double computeShooterCmd(double targetRpm, double wheelRpm) {
        long nowNs = System.nanoTime();
        double dt = lastShooterNs == 0 ? 0.02 : Math.min((nowNs - lastShooterNs) / 1e9, 0.1);
        lastShooterNs = nowNs;

        if (!encoderFeedback) {
            boostActive = false;
            cmdLast = clamp(targetRpm / SHOOTER_RPM_AT_FULL_POWER, 0, 1);
            return cmdLast;
        }

        double rawRate = lastMeasuredNs == 0 ? 0 : (wheelRpm - lastMeasuredRpm) / dt;
        rpmRate = rpmRate * 0.9 + clamp(rawRate, -4000, 4000) * 0.1;
        lastMeasuredRpm = wheelRpm;
        lastMeasuredNs = nowNs;

        double ff = clamp(targetRpm / SHOOTER_RPM_AT_FULL_POWER, 0, 1);
        double err = targetRpm - wheelRpm;

        if (SPINUP_BOOST && err > SPINUP_BOOST_RPM && wheelRpm + rpmRate * BOOST_LEAD_S < targetRpm) {
            boostActive = true;
            cmdLast = 1.0;
            return 1.0;
        }

        boostActive = false;
        rpmIntegral = clamp(rpmIntegral + err * dt, -RPM_INTEGRAL_MAX, RPM_INTEGRAL_MAX);
        cmdLast = clamp(ff + RPM_P_GAIN * err + RPM_I_GAIN * rpmIntegral - RPM_D_GAIN * rpmRate, 0, 1);
        return cmdLast;
    }

    private void updateEncoderHealth(double targetRpm, double wheelRpm, long nowMs) {
        if (targetRpm > 200 && wheelRpm < 30) {
            if (rpmZeroSinceMs == 0) rpmZeroSinceMs = nowMs;
            else if (nowMs - rpmZeroSinceMs > 1000) encoderFeedback = false;
        } else {
            rpmZeroSinceMs = 0;
            if (wheelRpm > 80) encoderFeedback = true;
        }
    }

    private void applyShooterPower(double mag) {
        double sp = mag * SHOOTER_SIGN;
        if (shooterL != null) shooterL.setPower(sp);
        if (shooterR != null) shooterR.setPower(sp * SHOOTER_RIGHT_SIGN);
    }

    private double encoderMotorRpm() {
        double vL = shooterL == null ? 0 : Math.abs(shooterL.getVelocity());
        if (vL > 1.0) return vL * 60.0 / SHOOTER_MOTOR_CPR;
        double vR = shooterR == null ? 0 : Math.abs(shooterR.getVelocity());
        return vR * 60.0 / SHOOTER_MOTOR_CPR;
    }

    private void updateBlocker(boolean feedingShot, long nowMs) {
        if (blocker == null || !BLOCKER_ENABLED) {
            prevFeeding = feedingShot;
            return;
        }
        if (feedingShot && !prevFeeding) {
            blockerDir = 1;
            blockerStopMs = nowMs + BLOCKER_OPEN_MS;
        } else if (!feedingShot && prevFeeding) {
            blockerDir = -1;
            blockerStopMs = nowMs + BLOCKER_CLOSE_MS;
        }
        prevFeeding = feedingShot;

        double pwr = (blockerDir != 0 && nowMs < blockerStopMs) ? blockerDir * BLOCKER_POWER : 0;
        if (pwr == 0) blockerDir = 0;
        double cmd = clamp(BLOCKER_INVERT ? -pwr : pwr, -1.0, 1.0);
        if (Double.isNaN(lastBlockerCmd) || Math.abs(cmd - lastBlockerCmd) > 1e-4) {
            blocker.setPower(cmd);
            lastBlockerCmd = cmd;
        }
    }

    private void updateFlower(long nowMs) {
        if (flower == null) return;
        double pwr = 0;
        if (gamepad1.dpad_up) {
            flowerDir = 0;
            pwr = FLOWER_JOG_POWER;
        } else if (gamepad1.dpad_down) {
            flowerDir = 0;
            pwr = -FLOWER_JOG_POWER;
        } else {
            if (gamepad1.a && !prevP1A) {
                flowerDir = 1;
                flowerStopMs = nowMs + FLOWER_UP_MS;
            } else if (gamepad1.b && !prevP1B) {
                flowerDir = -1;
                flowerStopMs = nowMs + FLOWER_DOWN_MS;
            }
            if (flowerDir != 0 && nowMs < flowerStopMs) {
                pwr = flowerDir * FLOWER_CR_POWER;
            } else {
                flowerDir = 0;
            }
        }
        prevP1A = gamepad1.a;
        prevP1B = gamepad1.b;

        double cmd = 0.5 + 0.5 * clamp(SERVO_INVERT ? -pwr : pwr, -1.0, 1.0);
        // Only write once flower is commanded (never twitch on Start)
        if (pwr != 0 || !Double.isNaN(lastFlowerCmd)) {
            if (Double.isNaN(lastFlowerCmd) || Math.abs(cmd - lastFlowerCmd) > 1e-4) {
                flower.setPosition(cmd);
                lastFlowerCmd = cmd;
            }
        }
    }

    private void updateTurret(long nowMs) {
        if (turretA == null && turretB == null) {
            turretState = "NOT FOUND";
            return;
        }
        boolean dRight = gamepad1.dpad_right || gamepad2.dpad_right;
        boolean dLeft = gamepad1.dpad_left || gamepad2.dpad_left;
        double dir = (dRight ? 1.0 : 0.0) - (dLeft ? 1.0 : 0.0);
        boolean fresh = haveTag && (nowMs - lastSeenMs) < MAX_STALE_MS;

        double pwr = 0;
        if (dir != 0) {
            turretArmed = true;
            pwr = dir * TURRET_POWER;
            turretState = dir > 0 ? "MAN RIGHT" : "MAN LEFT";
        } else if (LIMELIGHT_AIM_ENABLED && fresh) {
            turretArmed = true;
            double err = tx - AIM_OFFSET_DEG;
            if (Math.abs(err) <= AIM_DEADBAND_DEG) {
                pwr = 0;
                turretState = "LOCKED";
            } else {
                pwr = clamp(AIM_DIR * AIM_KP * err, -AIM_MAX_POWER, AIM_MAX_POWER);
                turretState = "TRACKING";
            }
        } else if (turretArmed) {
            pwr = 0;
            turretState = "STOP";
        } else {
            turretState = "IDLE";
            return;
        }

        double eff = clamp(TURRET_INVERT ? -pwr : pwr, -1.0, 1.0);
        double posA = 0.5 + 0.5 * eff;
        double posB = TURRET_MIRROR_B ? (1.0 - posA) : posA;

        if (turretA != null && (Double.isNaN(lastTurretPosA) || Math.abs(posA - lastTurretPosA) > 1e-4)) {
            turretA.setPosition(posA);
            lastTurretPosA = posA;
        }
        if (turretB != null && (Double.isNaN(lastTurretPosB) || Math.abs(posB - lastTurretPosB) > 1e-4)) {
            turretB.setPosition(posB);
            lastTurretPosB = posB;
        }

        if (dir != prevTurretDir) {
            prevTurretDir = dir;
            Log.i("TURRET_DBG", String.format("dir=%.0f state=%s pA=%d(%.3f) pB=%d(%.3f)",
                    dir, turretState, portOf(turretA), posA, portOf(turretB), posB));
        }
    }

    private void updateHiveTags(long nowMs) {
        if (limelight == null) {
            haveTag = false;
            return;
        }
        LLResult res = limelight.getLatestResult();
        if (res == null || !res.isValid()) {
            haveTag = false;
            hiveTa = 0;
            return;
        }
        List<LLResultTypes.FiducialResult> tags = res.getFiducialResults();
        if (tags == null || tags.isEmpty()) {
            haveTag = false;
            hiveTa = 0;
            return;
        }
        double sumTx = 0, sumTa = 0;
        int n = 0;
        for (LLResultTypes.FiducialResult t : tags) {
            for (int id : hiveTags) {
                if (t.getFiducialId() == id) {
                    sumTx += t.getTargetXDegrees();
                    sumTa += t.getTargetArea();
                    n++;
                    break;
                }
            }
        }
        if (n > 0) {
            tx = sumTx / n;
            hiveTa = sumTa / n;
            tagCount = n;
            lastSeenMs = nowMs;
            haveTag = true;
        } else {
            haveTag = false;
            hiveTa = 0;
            tagCount = 0;
        }
    }

    // ---- Helpers ----

    private DcMotorEx motor(String name) {
        try { return hardwareMap.get(DcMotorEx.class, name); }
        catch (Exception e) { return null; }
    }

    private Servo axonServo(String name) {
        try {
            Servo s = hardwareMap.get(Servo.class, name);
            if (s instanceof PwmControl) {
                try { ((PwmControl) s).setPwmRange(new PwmControl.PwmRange(500, 2500)); }
                catch (Exception ignored) { }
            }
            return s;
        } catch (Exception e) {
            return null;
        }
    }

    private CRServo crServo(String name) {
        try { return hardwareMap.get(CRServo.class, name); }
        catch (Exception e) { return null; }
    }

    private int portOf(Servo s) { return s == null ? -1 : s.getPortNumber(); }
    private int portOf(CRServo s) { return s == null ? -1 : s.getPortNumber(); }
    private double dead(double v) { return Math.abs(v) < STICK_DEADBAND ? 0 : v; }
    private double clamp(double v, double lo, double hi) { return Math.max(lo, Math.min(hi, v)); }

    private void stopAll() {
        setDrive(0, 0, 0, 0);
        if (intakeFirst != null) intakeFirst.setPower(0);
        if (intakeLast != null) intakeLast.setPower(0);
        applyShooterPower(0);
        if (flower != null && !Double.isNaN(lastFlowerCmd)) flower.setPosition(0.5);
        if (turretA != null && turretArmed) turretA.setPosition(0.5);
        if (turretB != null && turretArmed) turretB.setPosition(0.5);
        if (blocker != null) blocker.setPower(0);
        if (limelight != null) limelight.stop();
    }
}
