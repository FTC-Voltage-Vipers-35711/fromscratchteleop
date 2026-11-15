package org.firstinspires.ftc.teamcode.pedroPathing;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.List;

/**
 * Limelight AprilTag aim: points the turret at a tag, and can visual-servo the drivetrain
 * toward it.
 *
 * Turret: closed loop on the tag's tx angle. Each loop nudges the turret angle toward the
 * tag, so no camera calibration or absolute turret zero is needed — it just walks the
 * crosshair onto the tag. Works with a servo or a geared motor (picked automatically from
 * the robot config name "turret").
 *
 * Approach: right bumper drives the robot at the tag, strafing to keep it centered, and
 * stops when the tag fills APPROACH_TARGET_AREA percent of the image.
 *
 * Controls (gamepad 1):
 *   A       = toggle turret auto-aim (starts on)
 *   rightB  = hold to approach the tag (visual servo)
 *   B       = kill everything
 *   dpad up/down = nudge turret angle by hand (1 deg)
 */
@Configurable
@TeleOp(name = "Limelight Aim", group = "Vision")
public class LimelightAim extends OpMode {

    // ---- Limelight ----
    public static String LIMELIGHT_NAME = "limelight";   // must match the Driver Station config name
    public static int PIPELINE = 1;                       // pipe_fiducial
    public static int TARGET_TAG_ID = 0;                  // 0 = whichever tag is biggest
    public static double MAX_STALE_MS = 150;              // older than this = no target

    // ---- Turret ----
    public static String TURRET_NAME = "turret";
    public static double TURRET_MIN_DEG = -90, TURRET_MAX_DEG = 90;
    public static double TURRET_SERVO_DEG_PER_UNIT = 180;  // 1.0 of servo travel = 180 deg
    public static double TURRET_SERVO_CENTER = 0.5;        // servo value that means 0 deg
    public static double MOTOR_TICKS_PER_DEG = 5.0;
    public static double AIM_KP = 0.35;                    // deg turret per deg tx
    public static double AIM_MAX_STEP_DEG = 4;             // per loop, keeps it smooth
    public static double AIM_TOLERANCE_DEG = 0.8;
    public static boolean AIM_INVERT = false;              // flip if the turret runs away

    // ---- Approach ----
    // ta is a FRACTION of the image (0..1), not percent: 0.03 = the tag fills 3% of the frame.
    public static double APPROACH_TARGET_AREA = 0.03;
    public static double APPROACH_KP = 3.0;                // power per unit ta error
    public static double APPROACH_MAX = 0.45;
    public static double STRAFE_KP = 0.02;
    public static double DRIVE_MAX = 0.45;

    // ---- Hooded shooter ----
    public static String HOOD_NAME = "hood";
    public static String SHOOTER_NAME = "shooter";
    public static double TAG_HEIGHT_ABOVE_SHOOTER = 12;   // in, measure once
    public static double HOOD_SERVO_DEG_PER_UNIT = 180;
    public static double HOOD_SERVO_ZERO = 0.5;           // servo value at 0 deg
    public static double SHOOTER_RPM_AT_FULL_POWER = 6000; // measure with the flywheel free
    public static boolean SHOOTER_CONTROL = false;        // true = also move hood + flywheel

    private Servo hoodServo;
    private DcMotor shooterMotor;

    private Limelight3A limelight;
    private Servo turretServo;
    private DcMotor turretMotor;
    private Follower follower;

    private boolean aimEnabled = true;
    private boolean approaching;
    private double turretDeg = 0;

    // Last good frame, so telemetry stays readable between detections.
    private double tx, ty, ta;
    private int tagId = -1;
    private long lastSeenMs;
    private String llState = "no device";

    @Override
    public void init() {
        try {
            limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
            limelight.pipelineSwitch(PIPELINE);
            limelight.setPollRateHz(50);          // must be before start()
            limelight.start();
            llState = "ok";
        } catch (Exception e) {
            llState = "missing: " + e.getClass().getSimpleName();
        }

        try {
            turretServo = hardwareMap.get(Servo.class, TURRET_NAME);
        } catch (Exception ignored) { }

        if (turretServo == null) {
            try {
                turretMotor = hardwareMap.get(DcMotor.class, TURRET_NAME);
                turretMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            } catch (Exception ignored) { }
        }

        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(new com.pedropathing.geometry.Pose(0, 0, 0));

        try {
            hoodServo = hardwareMap.get(Servo.class, HOOD_NAME);
        } catch (Exception ignored) { }
        try {
            shooterMotor = hardwareMap.get(DcMotor.class, SHOOTER_NAME);
            shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        } catch (Exception ignored) { }

        telemetry.addData("limelight", llState);
        telemetry.addData("turret", turretServo != null ? "servo" : turretMotor != null ? "motor" : "not found");
        telemetry.update();
    }

    @Override
    public void start() {
        follower.startTeleopDrive(true);
    }

    @Override
    public void loop() {
        follower.update();

        if (gamepad1.aWasPressed()) aimEnabled = !aimEnabled;
        if (gamepad1.bWasPressed()) {
            aimEnabled = false;
            approaching = false;
        }
        if (gamepad1.dpadUpWasPressed()) turretDeg += 1;
        if (gamepad1.dpadDownWasPressed()) turretDeg -= 1;

        boolean haveTarget = readTarget();
        boolean fresh = haveTarget && (System.currentTimeMillis() - lastSeenMs) < MAX_STALE_MS;

        // ---- Turret ----
        if (aimEnabled && fresh && Math.abs(tx) > AIM_TOLERANCE_DEG) {
            double step = clamp(AIM_KP * tx, -AIM_MAX_STEP_DEG, AIM_MAX_STEP_DEG);
            turretDeg += AIM_INVERT ? -step : step;
        }
        turretDeg = clamp(turretDeg, TURRET_MIN_DEG, TURRET_MAX_DEG);
        driveTurret(turretDeg);

        // ---- Approach ----
        approaching = gamepad1.right_bumper;
        double fwd = 0, strafe = 0;
        if (approaching && fresh) {
            fwd = clamp(APPROACH_KP * (APPROACH_TARGET_AREA - ta), -0.25, APPROACH_MAX);
            strafe = clamp(-STRAFE_KP * tx, -DRIVE_MAX, DRIVE_MAX);   // +strafe = LEFT in Pedro
        }
        follower.setTeleOpDrive(fwd, strafe, 0, true);

        // ---- Shot solution ----
        double range = ShooterCalc.distanceFromArea(ta);
        double hoodDeg = ShooterCalc.hoodForDistance(range);
        double shotRpm = ShooterCalc.rpmForDistance(range);
        if (SHOOTER_CONTROL && fresh && range > 0) {
            if (hoodServo != null && !Double.isNaN(hoodDeg)) {
                hoodServo.setPosition(HOOD_SERVO_ZERO + hoodDeg / HOOD_SERVO_DEG_PER_UNIT);
            }
            if (shooterMotor != null && !Double.isNaN(shotRpm)) {
                shooterMotor.setPower(clamp(shotRpm / SHOOTER_RPM_AT_FULL_POWER, 0, 1));
            }
        }

        // ---- Telemetry ----
        LLStatus st = limelight != null ? limelight.getStatus() : null;
        telemetry.addLine("---- LIMELIGHT ----");
        telemetry.addData("state", llState);
        telemetry.addData("fps", st != null ? st.getFps() : 0);
        telemetry.addData("temp C", st != null ? st.getTemp() : 0);
        telemetry.addData("pipeline", st != null ? st.getPipelineIndex() + " " + st.getPipelineType() : "-");
        telemetry.addLine("---- TARGET ----");
        telemetry.addData("tag id", tagId);
        telemetry.addData("tx deg", tx);
        telemetry.addData("ty deg", ty);
        telemetry.addData("ta %", ta * 100);
        telemetry.addData("age ms", haveTarget ? System.currentTimeMillis() - lastSeenMs : -1);
        telemetry.addLine("---- OUTPUT ----");
        telemetry.addData("aim enabled", aimEnabled);
        telemetry.addData("turret deg", turretDeg);
        telemetry.addData("turret out", turretServo != null ? turretServo.getPosition() : turretMotor != null ? turretMotor.getPower() : 0);
        telemetry.addData("approach", approaching);
        telemetry.addLine("---- SHOT ----");
        telemetry.addData("range in", range);
        telemetry.addData("hood deg", hoodDeg);
        telemetry.addData("flywheel rpm", shotRpm);
        telemetry.addData("dist K", ShooterCalc.DIST_K);
        telemetry.update();
    }

    /** Updates tx/ty/ta/tagId from the newest frame. Returns false when there is no tag. */
    private boolean readTarget() {
        if (limelight == null) return false;
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) return false;

        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (tags == null || tags.isEmpty()) return false;

        LLResultTypes.FiducialResult best = null;
        for (LLResultTypes.FiducialResult t : tags) {
            if (TARGET_TAG_ID != 0 && t.getFiducialId() != TARGET_TAG_ID) continue;
            if (best == null || t.getTargetArea() > best.getTargetArea()) best = t;
        }
        if (best == null) return false;

        tx = best.getTargetXDegrees();
        ty = best.getTargetYDegrees();
        ta = best.getTargetArea();
        tagId = best.getFiducialId();
        lastSeenMs = System.currentTimeMillis();
        return true;
    }

    private void driveTurret(double deg) {
        if (turretServo != null) {
            turretServo.setPosition(TURRET_SERVO_CENTER + deg / TURRET_SERVO_DEG_PER_UNIT);
        } else if (turretMotor != null) {
            double currentDeg = turretMotor.getCurrentPosition() / MOTOR_TICKS_PER_DEG;
            turretMotor.setPower(clamp(0.02 * (deg - currentDeg), -0.6, 0.6));
        }
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    @Override
    public void stop() {
        if (limelight != null) limelight.stop();
        if (turretMotor != null) turretMotor.setPower(0);
        if (follower != null) follower.breakFollowing();
    }
}
