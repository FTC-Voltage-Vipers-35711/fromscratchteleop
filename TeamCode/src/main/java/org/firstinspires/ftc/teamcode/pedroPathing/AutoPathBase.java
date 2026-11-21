package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

/**
 * Base for the match autonomous paths.
 *
 * BELT-SLIP RULES these paths follow (learned the hard way, see AGENT_NOTES):
 *   1. No strafing. The robot's heading is ALWAYS the travel direction, or exactly its reverse
 *      (a straight backwards drive). A mecanum robot strafes whenever heading != travel, and
 *      strafing is what makes the belts slip.
 *   2. No big turns while moving. Every leg starts with a short 1.5 in "align" segment that
 *      carries the heading change, then the rest of the leg is driven with a constant heading.
 *      Turning over 1.5 in is close to a pivot, so almost no sideways scrub.
 *   3. The whole thing runs through {@link Ramp}, which caps follower power so no command steps.
 *
 * Waypoints are given in RED-side field inches (x, y, starting heading in degrees) and mirrored
 * for blue with x -> FIELD_WIDTH - x, heading -> 180 - heading.
 */
public abstract class AutoPathBase extends OpMode {

    /** True for the blue alliance (waypoints get mirrored). */
    protected abstract boolean isBlue();

    /** Red-side waypoints: {x, y, headingDeg} per point, in driving order. */
    protected abstract double[][] waypoints();

    /** Text shown on the Driver Station so the run can be identified. */
    protected abstract String autoName();

    public static double FIELD_WIDTH_IN = 144;
    /** Length of the align segment that carries the heading change, inches. */
    public static double ALIGN_IN = 1.5;
    /** Give up on a leg after this long, seconds. */
    public static double LEG_TIMEOUT_S = 9.0;

    private Follower follower;
    private Timer legTimer, autoTimer;
    private PathChain[] legs;
    private Pose startPose;
    private int legIndex;
    private boolean timedOut;
    private String state = "INIT";

    private Pose mirror(double x, double y, double headingDeg) {
        if (isBlue()) {
            return new Pose(FIELD_WIDTH_IN - x, y, Math.toRadians(180 - headingDeg));
        }
        return new Pose(x, y, Math.toRadians(headingDeg));
    }

    private static double wrap(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a <= -Math.PI) a += 2 * Math.PI;
        return a;
    }

    private void buildPaths() {
        double[][] w = waypoints();
        Pose[] p = new Pose[w.length];
        for (int i = 0; i < w.length; i++) p[i] = mirror(w[i][0], w[i][1], w[i][2]);
        startPose = p[0];

        legs = new PathChain[w.length - 1];
        double prevHeading = p[0].getHeading();

        for (int i = 1; i < w.length; i++) {
            Pose from = p[i - 1];
            Pose to = p[i];
            double dx = to.getX() - from.getX();
            double dy = to.getY() - from.getY();
            double len = Math.hypot(dx, dy);
            double travel = Math.atan2(dy, dx);

            // Face the way we drive, or exactly backwards (straight reverse). Never sideways.
            boolean reverse = Math.abs(wrap(travel + Math.PI - prevHeading))
                    < Math.abs(wrap(travel - prevHeading));
            double heading = reverse ? travel + Math.PI : travel;

            // Align over a short segment, then drive the rest with the heading locked.
            double alignIn = Math.min(ALIGN_IN, len * 0.4);
            Pose align = new Pose(from.getX() + dx / len * alignIn,
                    from.getY() + dy / len * alignIn, heading);

            legs[i - 1] = follower.pathBuilder()
                    .addPath(new BezierLine(from, align))
                    .setLinearHeadingInterpolation(prevHeading, heading)
                    .addPath(new BezierLine(align, new Pose(to.getX(), to.getY(), heading)))
                    .setConstantHeadingInterpolation(heading)
                    .build();

            prevHeading = heading;
        }
    }

    private void followNextLeg() {
        if (legIndex >= legs.length) {
            state = "DONE";
            return;
        }
        Ramp.reset();                       // power ramps up from a low start, no belt step
        follower.followPath(legs[legIndex], true);
        state = "LEG " + (legIndex + 1) + "/" + legs.length;
        legTimer.resetTimer();
    }

    @Override
    public void init() {
        legTimer = new Timer();
        autoTimer = new Timer();
        follower = Constants.createFollower(hardwareMap);
        buildPaths();
        follower.setStartingPose(startPose);

        telemetry.addData("auto", autoName());
        telemetry.addData("alliance", isBlue() ? "BLUE (mirrored)" : "RED");
        telemetry.addData("legs", legs.length);
        telemetry.addData("start", String.format("%.1f, %.1f @ %.0f deg",
                startPose.getX(), startPose.getY(), Math.toDegrees(startPose.getHeading())));
        telemetry.addLine("both pads: START to run");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        Ramp.apply(follower);
        follower.update();
        telemetry.addData("auto", autoName());
        telemetry.addData("x / y", "%.1f / %.1f", follower.getPose().getX(), follower.getPose().getY());
        telemetry.addData("heading", "%.0f", Math.toDegrees(follower.getPose().getHeading()));
        telemetry.update();
    }

    @Override
    public void start() {
        autoTimer.resetTimer();
        legIndex = 0;
        timedOut = false;
        followNextLeg();
    }

    @Override
    public void loop() {
        Ramp.apply(follower);
        follower.update();

        if (!timedOut && legIndex < legs.length) {
            if (!follower.isBusy()) {
                legIndex++;
                if (legIndex < legs.length) followNextLeg();
                else state = "DONE";
            } else if (legTimer.getElapsedTimeSeconds() > LEG_TIMEOUT_S) {
                timedOut = true;
                state = "TIMEOUT on leg " + (legIndex + 1);
                follower.breakFollowing();
            }
        }

        telemetry.addData("auto", autoName());
        telemetry.addData("alliance", isBlue() ? "BLUE" : "RED");
        telemetry.addData("state", state);
        telemetry.addData("elapsed s", "%.1f", autoTimer.getElapsedTimeSeconds());
        telemetry.addData("x / y", "%.1f / %.1f", follower.getPose().getX(), follower.getPose().getY());
        telemetry.addData("heading", "%.0f", Math.toDegrees(follower.getPose().getHeading()));
        telemetry.addData("busy", follower.isBusy());
        telemetry.addData("no strafe", "heading == travel direction");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (follower != null) follower.breakFollowing();
    }
}
