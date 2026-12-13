package org.firstinspires.ftc.teamcode.pedroPathing;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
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
@Disabled
@TeleOp(name = "Limelight Aim", group = "9 Diagnostics")
public class LimelightAim extends OpMode {

    // ---- Limelight ----
    public static String LIMELIGHT_NAME = "limelight";   // must match the Driver Station config name
    public static int PIPELINE = 1;                       // pipe_fiducial
    public static int TARGET_TAG_ID = 0;                  // 0 = whichever tag is biggest
    public static double MAX_STALE_MS = 150;              // older than this = no target

    // ---- Turret (two Axon servos; Turret.java owns names, mode and mapping) ----
    public static double TURRET_MIN_DEG = -90, TURRET_MAX_DEG = 90;
    public static double AIM_KP = 0.35;                    // deg turret per deg tx (position mode)
    public static double AIM_MAX_STEP_DEG = 4;             // per loop, keeps it smooth
    public static double AIM_POWER_PER_DEG = 0.03;         // continuous mode: power per deg tx
    public static double AIM_MAX_POWER = 0.6;
    public static double AIM_TOLERANCE_DEG = 0.8;
    /** Camera-to-barrel angle; aim until tx equals this. 0 = camera parallel to the barrel. */
    public static double AIM_OFFSET_DEG = 0;
    public static boolean AIM_INVERT = false;              // flip if the turret runs away

    // ---- Approach ----
    // ta is a FRACTION of the image (0..1), not percent: 0.03 = the tag fills 3% of the frame.
    public static double APPROACH_TARGET_AREA = 0.03;
    public static double APPROACH_KP = 3.0;                // power per unit ta error
    public static double APPROACH_MAX = 0.45;
    public static double STRAFE_KP = 0.02;
    public static double DRIVE_MAX = 0.45;

    // ---- Fixed-hood shooter (distance -> flywheel RPM only, see ShooterCalc) ----
    // The flywheel is driven by two motors (turretShooter1 / turretShooter2 in simpleMechanamDrive).
    public static String[] SHOOTER_NAMES = {"turretShooter1", "turretShooter2", "shooter"};
    public static boolean SHOOTER_B_REVERSED = true;    // motors spin the same way with equal commands -> invert B
    public static boolean SHOOTER_INVERT = false;          // flips BOTH wheels; false spins the shooting way (set 2026-11-20)
    public static double SHOOTER_RPM_AT_FULL_POWER = 6000; // measure with the flywheel free
    public static boolean SHOOTER_CONTROL = false;         // true = also spin the flywheel

    private DcMotor shooterA, shooterB;

    private Limelight3A limelight;
    private Turret turret;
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
            limelight.setPollRateHz(20);          // must be before start()
            limelight.start();
            llState = "ok";
        } catch (Exception e) {
            llState = "missing: " + e.getClass().getSimpleName();
        }

        turret = Turret.find(hardwareMap);

        // A servo-only robot config has no drive motors or Pinpoint: stay camera-only instead of crashing.
        try {
            follower = Constants.createFollower(hardwareMap);
            follower.setStartingPose(new com.pedropathing.geometry.Pose(0, 0, 0));
        } catch (Exception e) {
            follower = null;
        }

        for (String name : SHOOTER_NAMES) {
            if (shooterA == null) {
                try {
                    DcMotor m = hardwareMap.get(DcMotor.class, name);
                    if (m != null) {
                        m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                        shooterA = m;
                    }
                } catch (Exception ignored) { }
            } else if (shooterB == null) {
                try {
                    DcMotor m = hardwareMap.get(DcMotor.class, name);
                    if (m != null) {
                        m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                        shooterB = m;
                    }
                } catch (Exception ignored) { }
            }
        }

        telemetry.addData("limelight", llState);
        telemetry.addData("turret", turret == null ? "NOT FOUND in this config" : turret.describe());
        telemetry.update();
    }

    @Override
    public void start() {
        if (follower != null) follower.startTeleopDrive(true);
    }

    @Override
    public void loop() {
        if (follower != null) follower.update();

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
        double aimError = tx - AIM_OFFSET_DEG;
        boolean aimed = aimEnabled && fresh && Math.abs(aimError) > AIM_TOLERANCE_DEG;
        if (turret != null) {
            if (turret.isContinuous()) {
                turret.setPower(aimed
                        ? clamp((AIM_INVERT ? -1 : 1) * AIM_POWER_PER_DEG * aimError, -AIM_MAX_POWER, AIM_MAX_POWER)
                        : 0);
            } else {
                if (aimed) {
                    double step = clamp(AIM_KP * aimError, -AIM_MAX_STEP_DEG, AIM_MAX_STEP_DEG);
                    turretDeg += AIM_INVERT ? -step : step;
                }
                turretDeg = clamp(turretDeg, TURRET_MIN_DEG, TURRET_MAX_DEG);
                turret.setAngleDeg(turretDeg);
            }
        }

        // ---- Approach ----
        approaching = gamepad1.right_bumper;
        double fwd = 0, strafe = 0;
        if (approaching && fresh) {
            fwd = clamp(APPROACH_KP * (APPROACH_TARGET_AREA - ta), -0.25, APPROACH_MAX);
            strafe = clamp(-STRAFE_KP * tx, -DRIVE_MAX, DRIVE_MAX);   // +strafe = LEFT in Pedro
        }
        if (follower != null) follower.setTeleOpDrive(fwd, strafe, 0, true);

        // ---- Shot solution: fixed hood, so distance only sets flywheel speed ----
        double range = ShooterCalc.distanceFromArea(ta);
        double shotRpm = ShooterCalc.rpmForDistance(range);
        double ballisticRpm = ShooterCalc.rpmForDistanceBallistic(range);
        if (SHOOTER_CONTROL && fresh && range > 0 && shooterA != null && !Double.isNaN(shotRpm)) {
            setShooterPower(clamp(shotRpm / SHOOTER_RPM_AT_FULL_POWER, 0, 1));
        }

        // ---- Telemetry ----
        boolean llUp = limelight != null && limelight.isConnected();
        LLStatus st = null;   // blocking HTTP call: never on the loop thread
        telemetry.addLine("---- LIMELIGHT ----");
        telemetry.addData("state", llState);
        telemetry.addData("connected", llUp ? "yes, " + limelight.getTimeSinceLastUpdate() + " ms old" : "no");
        telemetry.addLine("---- TARGET ----");
        telemetry.addData("tag id", tagId);
        telemetry.addData("tx deg", tx);
        telemetry.addData("ty deg", ty);
        telemetry.addData("ta %", ta * 100);
        telemetry.addData("age ms", haveTarget ? System.currentTimeMillis() - lastSeenMs : -1);
        telemetry.addLine("---- OUTPUT ----");
        telemetry.addData("aim enabled", aimEnabled);
        telemetry.addData("turret deg", turretDeg);
        telemetry.addData("turret A out", turret == null ? 0 : turret.reported());
        telemetry.addData("turret B out", turret == null ? 0 : turret.reportedB());
        telemetry.addData("approach", approaching);
        telemetry.addLine("---- SHOT ----");
        telemetry.addData("range in", range);
        telemetry.addData("hood (fixed) deg", ShooterCalc.HOOD_ANGLE_DEG);
        telemetry.addData("rpm (measured table)", shotRpm);
        telemetry.addData("rpm (ballistic)", ballisticRpm);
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

    /** Both flywheel motors, second one reversed if it is mounted facing the other way. */
    private void setShooterPower(double power) {
        double p = SHOOTER_INVERT ? -power : power;
        if (shooterA != null) shooterA.setPower(p);
        if (shooterB != null) shooterB.setPower(SHOOTER_B_REVERSED ? -p : p);
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    @Override
    public void stop() {
        if (limelight != null) limelight.stop();
        if (turret != null) turret.stop();
        setShooterPower(0);
        if (follower != null) follower.breakFollowing();
    }
}
