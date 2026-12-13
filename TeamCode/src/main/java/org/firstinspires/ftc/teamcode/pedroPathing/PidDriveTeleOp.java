package org.firstinspires.ftc.teamcode.pedroPathing;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

/**
 * PID-assisted mecanum TeleOp (robot-centric, uses the Pinpoint pose through Pedro's follower).
 *
 *  - HEADING HOLD: whenever you are not turning, a PD loop holds the heading you had when you
 *    let go of the turn stick, so the robot does not rotate on its own (this is what cancels
 *    the sideways drift when strafing).
 *  - STRAIGHT FORWARD/BACK: when you push the left stick purely forward or back, the robot locks
 *    onto the line it started on and a P loop pushes it back onto that line if it wanders.
 *  - STRAIGHT STRAFE: same thing for pure left/right: it holds the line and corrects forward/back drift.
 *  - TURNS: the right stick turns normally; the heading target follows the robot while you turn.
 *  - Diagonal driving only gets heading hold.
 *
 * Controls (gamepad 1):
 *   left stick  = drive/strafe     right stick X = turn
 *   left bumper = slow mode        A = reset pose + heading target to 0
 *
 * All gains are public static, so they can be edited live in Panels.
 *
 * TUNING STATUS (11-14): autonomous + every Pedro tuner is tuned and verified — clean runs.
 * The heading-hold PID in this TeleOp is the one thing still open: it settles without hunting,
 * but HEADING_KP / HEADING_KD / TURN_HOLD_RAMP_PER_SECOND still want a pass on the field.
 * Everything else here works.
 */
@Configurable
@Disabled
@TeleOp(name = "PID Drive TeleOp", group = "9 Diagnostics")
public class PidDriveTeleOp extends OpMode {

    // ---- Heading hold (PD). Units: radians in, motor power out. ----
    public static double HEADING_KP = 0.8;
    public static double HEADING_KD = 0.15;
    public static double HEADING_MAX_POWER = 0.55;
    public static double HEADING_DEADBAND_RAD = Math.toRadians(0.5);
    // Deadband alone made it hunt: it dropped all correction while still spinning, then
    // slammed back the other way. Only call it settled when it is also nearly stopped.
    public static double HEADING_RATE_DEADBAND = 0.10;   // rad/s

    // ---- Cross-track line hold (P). Units: inches in, motor power out. ----
    public static double LINE_KP = 0.04;
    public static double LINE_MAX_POWER = 0.25;
    public static double LINE_RELOCK_INCHES = 10;   // if bumped this far off the line, take a new line

    // ---- Driver feel ----
    public static double STICK_DEADBAND = 0.06;
    public static double SLOW_MODE_SCALE = 0.4;

    // ---- Belt-drive ramp: max change in drive power per second (same 0 -> 1 in 1 s as Ramp) ----
    public static double RAMP_PER_SECOND = 1.0 / Ramp.SECONDS;
    // Heading hold is a feedback loop; slewing its output at 1/s starved it and caused the
    // oscillation. Stick turns keep the slow ramp, hold corrections step harder.
    public static double TURN_HOLD_RAMP_PER_SECOND = 6.0;

    private enum Lock { NONE, FORWARD, STRAFE }

    private Follower follower;

    private double targetHeading;
    private double prevHeading;
    private long prevNanos;
    private double headingRate;       // rad/s, lightly filtered

    private double slewForward, slewStrafe, slewTurn;   // last commanded powers after ramp

    private Lock lock = Lock.NONE;
    private double lockX, lockY;

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(new Pose(0, 0, 0));
        telemetry.addLine("PID Drive TeleOp ready. A = reset pose/heading target.");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        follower.update();
    }

    @Override
    public void start() {
        follower.startTeleopDrive(true);   // brake mode so it stops cleanly
        follower.update();
        targetHeading = follower.getPose().getHeading();
        prevHeading = targetHeading;
        prevNanos = System.nanoTime();
    }

    @Override
    public void loop() {
        follower.update();

        if (gamepad1.aWasPressed()) {
            follower.setPose(new Pose(0, 0, 0));
            targetHeading = 0;
            prevHeading = follower.getPose().getHeading();   // stale 0 spiked the D term
            lock = Lock.NONE;
        }

        Pose pose = follower.getPose();
        double heading = pose.getHeading();

        // Heading rate (rad/s) from the pose, with wrap handling and light smoothing.
        long now = System.nanoTime();
        double dt = Math.max((now - prevNanos) / 1e9, 1e-3);
        double rawRate = wrapPi(heading - prevHeading) / dt;
        headingRate = 0.3 * headingRate + 0.7 * rawRate;   // light filter: heavy smoothing lags the D term
        prevHeading = heading;
        prevNanos = now;

        // ---- Sticks (Pedro: +forward, +strafe = LEFT, +turn = counterclockwise) ----
        double forward = deadband(-gamepad1.left_stick_y);
        double strafe = deadband(-gamepad1.left_stick_x);
        double turn = deadband(-gamepad1.right_stick_x);

        double scale = gamepad1.left_bumper ? SLOW_MODE_SCALE : 1.0;
        forward *= scale;
        strafe *= scale;
        turn *= scale;

        boolean turning = Math.abs(turn) > 0;

        // ---- Heading: follow the robot while turning, hold when not ----
        double turnCmd;
        double headingError = 0;
        if (turning) {
            targetHeading = heading;
            turnCmd = turn;
        } else {
            headingError = wrapPi(targetHeading - heading);
            boolean settled = Math.abs(headingError) < HEADING_DEADBAND_RAD
                    && Math.abs(headingRate) < HEADING_RATE_DEADBAND;
            turnCmd = settled ? 0 : HEADING_KP * headingError - HEADING_KD * headingRate;
            turnCmd = clamp(turnCmd, -HEADING_MAX_POWER, HEADING_MAX_POWER);
        }

        // ---- Straight-line lock ----
        boolean forwardOnly = !turning && forward != 0 && strafe == 0;
        boolean strafeOnly = !turning && strafe != 0 && forward == 0;
        Lock wanted = forwardOnly ? Lock.FORWARD : strafeOnly ? Lock.STRAFE : Lock.NONE;

        if (wanted != lock) {
            lock = wanted;
            lockX = pose.getX();
            lockY = pose.getY();
        }

        double forwardCmd = forward;
        double strafeCmd = strafe;
        double crossError = 0;

        if (lock != Lock.NONE) {
            double h = targetHeading;
            double dx = pose.getX() - lockX;
            double dy = pose.getY() - lockY;
            if (lock == Lock.FORWARD) {
                // Error to the robot's LEFT of the line we are driving along.
                crossError = dx * -Math.sin(h) + dy * Math.cos(h);
            } else {
                // Error to the robot's FRONT of the line we are strafing along.
                crossError = dx * Math.cos(h) + dy * Math.sin(h);
            }

            if (Math.abs(crossError) > LINE_RELOCK_INCHES) {
                // Got shoved far off: take a fresh line from here instead of fighting it.
                lockX = pose.getX();
                lockY = pose.getY();
                crossError = 0;
            }

            double correction = clamp(-LINE_KP * crossError, -LINE_MAX_POWER, LINE_MAX_POWER);
            if (lock == Lock.FORWARD) {
                strafeCmd += correction;
            } else {
                forwardCmd += correction;
            }
        }

        // Ramp forward and strafe so belts do not slip on a power step (also on release).
        // Turn gets the slow ramp only while you are actually steering it with the stick.
        double driveStep = RAMP_PER_SECOND * dt;
        double turnStep = (turning ? RAMP_PER_SECOND : TURN_HOLD_RAMP_PER_SECOND) * dt;
        slewForward = slew(slewForward, clamp(forwardCmd, -1, 1), driveStep);
        slewStrafe = slew(slewStrafe, clamp(strafeCmd, -1, 1), driveStep);
        slewTurn = slew(slewTurn, clamp(turnCmd, -1, 1), turnStep);

        follower.setTeleOpDrive(slewForward, slewStrafe, slewTurn, true);

        telemetry.addData("mode", turning ? "TURNING" : "HEADING HOLD");
        telemetry.addData("line lock", lock);
        telemetry.addData("heading (deg)", Math.toDegrees(heading));
        telemetry.addData("target heading (deg)", Math.toDegrees(targetHeading));
        telemetry.addData("heading error (deg)", Math.toDegrees(headingError));
        telemetry.addData("cross-track error (in)", crossError);
        telemetry.addData("x", pose.getX());
        telemetry.addData("y", pose.getY());
        telemetry.addData("slow mode", gamepad1.left_bumper);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (follower != null) {
            follower.breakFollowing();
        }
    }

    private static double deadband(double v) {
        return Math.abs(v) < STICK_DEADBAND ? 0 : v;
    }

    private static double slew(double current, double target, double step) {
        return current + clamp(target - current, -step, step);
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    private static double wrapPi(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a <= -Math.PI) a += 2 * Math.PI;
        return a;
    }
}
