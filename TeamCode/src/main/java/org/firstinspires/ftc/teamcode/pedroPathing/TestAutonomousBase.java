package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

/**
 * Shared logic for the Red and Blue test autonomous OpModes.
 *
 * Two paths from the Pedro Pathing Visualizer (both straight lines), drawn for the RED side:
 *   Path 1: start (56, 8)       -> middle (22, 47.01),   linear heading 90 -> 180 deg
 *   Path 2: middle (22, 47.01)  -> end (9.03, 96.52),    tangential heading, reversed
 *           (robot faces backward along the path)
 *
 * BLUE is the mirror image across the field's vertical center line (field is 144 in wide):
 *   x -> 144 - x      heading -> 180 deg - heading
 * Tangential-reversed heading mirrors itself automatically, so path 2 is unchanged in form.
 *
 * Drive motors and the Pinpoint (hardware name "pc") are configured in Constants.java.
 */
public abstract class TestAutonomousBase extends OpMode {

    /** True for the blue alliance (mirrored paths), false for red. */
    protected abstract boolean isBlue();

    private Follower follower;
    private Timer pathTimer, opModeTimer;

    // Safety timeout for each path, in seconds. Each leg is about 51 in long.
    private static final double PATH_TIMEOUT_SECONDS = 8.0;

    public enum PathState {
        DRIVE_STARTPOS_MIDPOS,
        WAIT_FOR_PATH_1,
        DRIVE_MIDPOS_ENDPOS,
        WAIT_FOR_PATH_2,
        DONE
    }

    private PathState pathState;

    // Set true if a path hit the timeout instead of finishing on its own.
    private boolean path1TimedOut = false;
    private boolean path2TimedOut = false;

    private Pose startPose, midPose, endPose;
    private PathChain driveStartToMid, driveMidToEnd;

    /** Builds a pose from RED-side visualizer numbers, mirroring it when running as blue. */
    private Pose pose(double x, double y, double headingDeg) {
        if (isBlue()) {
            return new Pose(144 - x, y, Math.toRadians(180 - headingDeg));
        }
        return new Pose(x, y, Math.toRadians(headingDeg));
    }

    public void buildPaths() {
        // RED-side numbers from the visualizer.
        startPose = pose(56, 8, 90);
        midPose = pose(22, 47.01, 180);
        // End heading comes from the tangential-reversed interpolation on path 2 (travel
        // direction is about 104.7 deg, so facing backward it ends near 284.7 deg).
        endPose = pose(9.03, 96.52, 284.7);

        // Path 1: linear heading, always turning the shortest way.
        double path1EndHeading = shortestTarget(startPose.getHeading(), midPose.getHeading());
        driveStartToMid = follower.pathBuilder()
                .addPath(new BezierLine(startPose, midPose))
                .setLinearHeadingInterpolation(startPose.getHeading(), path1EndHeading)
                .build();

        // Path 2: "tangential, reversed" means the robot faces backward along the path.
        // On a straight line that is one fixed heading: travel direction + 180 deg.
        // Turn smoothly from the current heading to it, taking the shortest way around.
        double travelAngle = Math.atan2(endPose.getY() - midPose.getY(),
                endPose.getX() - midPose.getX());
        double reversedHeading = travelAngle + Math.PI;
        double path2EndHeading = shortestTarget(midPose.getHeading(), reversedHeading);
        driveMidToEnd = follower.pathBuilder()
                .addPath(new BezierLine(midPose, endPose))
                .setLinearHeadingInterpolation(midPose.getHeading(), path2EndHeading)
                .build();
    }

    /** Wraps an angle into (-pi, pi]. */
    private static double wrapPi(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle <= -Math.PI) angle += 2 * Math.PI;
        return angle;
    }

    /** Returns a target heading equal to `to`, unwrapped so the turn from `from` is the shortest. */
    private static double shortestTarget(double from, double to) {
        return from + wrapPi(to - from);
    }

    public void setPathState(PathState newState) {
        pathState = newState;
        pathTimer.resetTimer();
    }

    public void autonomousPathUpdate() {
        switch (pathState) {
            case DRIVE_STARTPOS_MIDPOS:
                Ramp.reset();
                follower.followPath(driveStartToMid, true);
                setPathState(PathState.WAIT_FOR_PATH_1);
                break;

            case WAIT_FOR_PATH_1:
                if (!follower.isBusy()) {
                    setPathState(PathState.DRIVE_MIDPOS_ENDPOS);
                } else if (pathTimer.getElapsedTimeSeconds() > PATH_TIMEOUT_SECONDS) {
                    // Path 1 did not finish: flag it and stop instead of
                    // starting path 2 from the wrong place.
                    path1TimedOut = true;
                    follower.breakFollowing();
                    setPathState(PathState.DONE);
                }
                break;

            case DRIVE_MIDPOS_ENDPOS:
                Ramp.reset();
                follower.followPath(driveMidToEnd, true);
                setPathState(PathState.WAIT_FOR_PATH_2);
                break;

            case WAIT_FOR_PATH_2:
                if (!follower.isBusy()) {
                    // holdEnd=true keeps the follower holding the end pose.
                    setPathState(PathState.DONE);
                } else if (pathTimer.getElapsedTimeSeconds() > PATH_TIMEOUT_SECONDS) {
                    path2TimedOut = true;
                    follower.breakFollowing();
                    setPathState(PathState.DONE);
                }
                break;

            case DONE:
                // Autonomous finished; follower keeps holding the last pose
                // (unless a timeout stopped it).
                break;
        }
    }

    @Override
    public void init() {
        pathTimer = new Timer();
        opModeTimer = new Timer();

        follower = Constants.createFollower(hardwareMap);
        buildPaths();
        follower.setStartingPose(startPose);

        telemetry.addData("Alliance", isBlue() ? "BLUE (mirrored)" : "RED");
        telemetry.addLine("Initialized. Ready to start.");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        Ramp.apply(follower);
        follower.update();
        telemetry.addData("Alliance", isBlue() ? "BLUE (mirrored)" : "RED");
        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData("heading (deg)", Math.toDegrees(follower.getPose().getHeading()));
        telemetry.update();
    }

    @Override
    public void start() {
        opModeTimer.resetTimer();
        setPathState(PathState.DRIVE_STARTPOS_MIDPOS);
    }

    @Override
    public void loop() {
        Ramp.apply(follower);
        follower.update();
        autonomousPathUpdate();

        telemetry.addData("Alliance", isBlue() ? "BLUE (mirrored)" : "RED");
        telemetry.addData("path state", pathState);
        telemetry.addData("state time (s)", pathTimer.getElapsedTimeSeconds());
        telemetry.addData("opmode time (s)", opModeTimer.getElapsedTimeSeconds());
        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData("heading (deg)", Math.toDegrees(follower.getPose().getHeading()));
        telemetry.addData("busy", follower.isBusy());
        telemetry.addData("path 1 TIMED OUT", path1TimedOut);
        telemetry.addData("path 2 TIMED OUT", path2TimedOut);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (follower != null) {
            follower.breakFollowing();
        }
    }
}
