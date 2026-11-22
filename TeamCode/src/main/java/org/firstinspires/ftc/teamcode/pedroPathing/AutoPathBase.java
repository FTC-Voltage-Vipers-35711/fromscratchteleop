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

import java.util.List;

/**
 * Base for the match autonomous paths.
 *
 * BELT-SLIP RULES these paths follow (see AGENT_NOTES):
 *   1. No strafing. Heading is ALWAYS the travel direction, or exactly its reverse.
 *   2. No big turns while moving: each leg starts with a 1.5 in align segment that carries the
 *      heading change, then drives straight with the heading locked.
 *   3. Everything runs through {@link Ramp}, which caps follower power so no command steps.
 *
 * Optional opening shot (garden autos): spin the wheel to the table speed for the measured
 * distance, lock the turret on this alliance's hive, feed discs, THEN drive the path.
 */
public abstract class AutoPathBase extends OpMode {

    protected abstract boolean isBlue();
    protected abstract double[][] waypoints();
    protected abstract String autoName();

    /** Aim bias for the auto shot, degrees. Positive aims further LEFT (stops with tx = +offset). */
    protected double autoAimOffsetDeg() { return 0; }

    /**
     * Added to the table rpm for the auto shot. Negative = slower = lands lower on the hive.
     * The table was tuned in TeleOp (ammo fed by hand) and in an auto the disc sits in the wheel
     * differently, so the same rpm lands ON TOP of the hive. -120 was still ~3 in high (blue
     * garden, 2026-11-21) so the default is now -250. One number, all autos.
     */
    protected double autoRpmTrim() { return -250.0; }

    /** Push every INTERMEDIATE waypoint this far along its incoming leg (0 = untouched). */
    protected double viaExtendIn() { return 0; }

    /** Length of the align segment that carries the heading change. Shorter = pivot faster. */
    protected double alignIn() { return ALIGN_IN; }

    /** Override true for the garden autos: shoot first, then drive. */
    protected boolean shootsFirst() { return false; }

    /**
     * Push the FINAL waypoint this many inches further along the last leg, so the robot finishes
     * properly inside the parking zone instead of hanging one wheel over the line. 0 = no change.
     */
    protected double finalExtendIn() { return 0; }

    /**
     * Wait this long (seconds) at the start for this alliance's hive tag. 0 = do not wait.
     * If the tag shows up inside the window the robot aims, shoots and then drives; if it never
     * shows up it just drives the path. Used by the loading-zone autos.
     */
    protected double waitForTagS() { return 0; }

    public static double FIELD_WIDTH_IN = 144;
    public static double ALIGN_IN = 1.5;
    public static double LEG_TIMEOUT_S = 9.0;

    // ---- opening shot ----
    public static String LIMELIGHT_NAME = "limelight";
    public static int PIPELINE = 1;
    public static int[] RED_HIVE_TAGS = {30, 31, 32, 33, 34, 35, 36, 37};
    public static int[] BLUE_HIVE_TAGS = {38, 39, 40, 41, 42, 43, 44, 45};
    /** Fallback only, when the camera cannot see the hive: the power that scored in testing. */
    public static double AUTO_SHOT_POWER = 0.64;
    /** Seconds to keep feeding once the shot is ready. */
    public static double FIRE_S = 1.4;
    /** Give up waiting for wheel/turret and just fire. */
    public static double AIM_TIMEOUT_S = 4.0;
    public static double WHEEL_READY_RPM = 150;
    public static double TURRET_READY_DEG = 2.5;
    public static double FEED_POWER = 1.0;

    private enum Phase { WAIT_TAG, AIM, FIRE, DRIVE }

    private Follower follower;
    private Timer legTimer, autoTimer, phaseTimer;
    private PathChain[] legs;
    private Pose startPose;
    private int legIndex;
    private long lastPosLogMs;
    private boolean timedOut;

    private Limelight3A limelight;
    private Turret turret;
    private final TurretAim aim = new TurretAim();
    private DcMotor shooterA, shooterB, intake;

    private Phase phase = Phase.DRIVE;
    private double tx, range = -1;
    private boolean haveTag;
    private String state = "INIT";

    // ---- field mirroring ----
    /**
     * How the blue variant is derived from the red waypoints.
     *   default      : mirror across the field's vertical centre line (x -> 144 - x)
     *   rotate180()  : half-turn about the field centre (x -> 144 - x, y -> 144 - y, heading + 180)
     * The loading-zone paths are END-TO-END on the field, so they need the half-turn, not the
     * vertical mirror - with the mirror the robot drove to the wrong side (2026-11-21).
     */
    protected boolean rotate180() { return false; }

    /**
     * Mirror across the field's HORIZONTAL centre line (y -> 144 - y, heading -> -heading).
     * The blue garden sits at the opposite END of the field from the red one (like the loading
     * zones), not beside it, so the vertical mirror drove it the wrong way across the field.
     */
    protected boolean mirrorY() { return false; }

    /** False when the subclass supplies its own blue-side waypoints and needs no mirroring. */
    protected boolean mirrorPaths() { return true; }

    private Pose mirror(double x, double y, double headingDeg) {
        if (isBlue()) {
            if (rotate180()) {
                return new Pose(FIELD_WIDTH_IN - x, FIELD_WIDTH_IN - y,
                        Math.toRadians(headingDeg + 180));
            }
            if (mirrorY()) {
                return new Pose(x, FIELD_WIDTH_IN - y, Math.toRadians(-headingDeg));
            }
            return new Pose(FIELD_WIDTH_IN - x, y, Math.toRadians(180 - headingDeg));
        }
        return new Pose(x, y, Math.toRadians(headingDeg));
    }

    /** Keep a field coordinate on the mat. */
    private static double clampField(double v) {
        return Math.max(0, Math.min(FIELD_WIDTH_IN, v));
    }

    private static double wrap(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a <= -Math.PI) a += 2 * Math.PI;
        return a;
    }

    private void buildPaths() {
        double[][] w = waypoints();
        Pose[] p = new Pose[w.length];
        boolean mirroring = isBlue() && mirrorPaths();
        for (int i = 0; i < w.length; i++) {
            p[i] = mirroring ? mirror(w[i][0], w[i][1], w[i][2])
                    : new Pose(w[i][0], w[i][1], Math.toRadians(w[i][2]));
        }
        startPose = p[0];

        // Optional: carry intermediate waypoints further along their incoming leg.
        double via = viaExtendIn();
        if (Math.abs(via) > 0.01) {
            for (int i = 1; i < p.length - 1; i++) {
                Pose prev = p[i - 1], here = p[i];
                double vx = here.getX() - prev.getX(), vy = here.getY() - prev.getY();
                double vl = Math.hypot(vx, vy);
                if (vl > 1e-6) {
                    p[i] = new Pose(clampField(here.getX() + vx / vl * via),
                            clampField(here.getY() + vy / vl * via), here.getHeading());
                }
            }
        }

        // Optional: carry the last point further along the last travel direction (parking).
        double extend = finalExtendIn();
        if (Math.abs(extend) > 0.01 && p.length >= 2) {
            Pose a = p[p.length - 2], b = p[p.length - 1];
            double dx = b.getX() - a.getX(), dy = b.getY() - a.getY();
            double len = Math.hypot(dx, dy);
            if (len > 1e-6) {
                double e2 = Math.max(-len * 0.8, Math.min(len * 0.8, extend));   // never invert the leg
                Pose e = new Pose(
                        clampField(b.getX() + dx / len * e2),
                        clampField(b.getY() + dy / len * e2),
                        b.getHeading());
                android.util.Log.i("AUTO_PATH", String.format(
                        "final point extended %.1f in: (%.1f, %.1f) -> (%.1f, %.1f)",
                        extend, b.getX(), b.getY(), e.getX(), e.getY()));
                p[p.length - 1] = e;
            }
        }

        legs = new PathChain[w.length - 1];
        double prevHeading = p[0].getHeading();
        for (int i = 1; i < w.length; i++) {
            Pose from = p[i - 1], to = p[i];
            double dx = to.getX() - from.getX(), dy = to.getY() - from.getY();
            double len = Math.hypot(dx, dy);
            double travel = Math.atan2(dy, dx);
            boolean reverse = Math.abs(wrap(travel + Math.PI - prevHeading))
                    < Math.abs(wrap(travel - prevHeading));
            double heading = reverse ? travel + Math.PI : travel;

            double alignIn = Math.min(alignIn(), len * 0.4);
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

    // ---- opening shot plumbing ----

    private int[] hiveTags() { return isBlue() ? BLUE_HIVE_TAGS : RED_HIVE_TAGS; }

    private void readHive() {
        if (limelight == null) { haveTag = false; return; }
        LLResult r = limelight.getLatestResult();
        if (r == null || !r.isValid()) { haveTag = false; return; }
        List<LLResultTypes.FiducialResult> tags = r.getFiducialResults();
        if (tags == null || tags.isEmpty()) { haveTag = false; return; }

        double sumTx = 0, sumTa = 0;
        int n = 0;
        for (LLResultTypes.FiducialResult t : tags) {
            for (int id : hiveTags()) {
                if (t.getFiducialId() == id) {
                    sumTx += t.getTargetXDegrees();
                    sumTa += t.getTargetArea();
                    n++;
                    break;
                }
            }
        }
        if (n == 0) { haveTag = false; return; }
        tx = sumTx / n;                        // midpoint of the hive, same rule as the TeleOp
        range = ShooterCalc.distanceFromArea(sumTa / n);
        haveTag = true;
    }

    private double wheelRpm() {
        DcMotor enc = shooterB != null ? shooterB : shooterA;
        if (!(enc instanceof DcMotorEx)) return 0;
        double ticks = Math.abs(((DcMotorEx) enc).getVelocity());
        return ticks * 60.0 / CompetitionTeleOp.SHOOTER_MOTOR_CPR
                * CompetitionTeleOp.SHOOTER_WHEEL_PER_MOTOR;
    }

    private void setWheelRpm(double rpm) {
        DcMotorEx a = shooterA instanceof DcMotorEx ? (DcMotorEx) shooterA : null;
        double motorRpm = rpm / Math.max(0.01, CompetitionTeleOp.SHOOTER_WHEEL_PER_MOTOR);
        double ticks = motorRpm * CompetitionTeleOp.SHOOTER_MOTOR_CPR / 60.0;
        if (a == null) { setWheelPower(AUTO_SHOT_POWER); return; }
        a.setVelocity(LimelightAim.SHOOTER_INVERT ? -ticks : ticks);
        if (shooterB instanceof DcMotorEx) {
            double bt = LimelightAim.SHOOTER_B_REVERSED
                    ? (LimelightAim.SHOOTER_INVERT ? ticks : -ticks)
                    : (LimelightAim.SHOOTER_INVERT ? -ticks : ticks);
            ((DcMotorEx) shooterB).setVelocity(bt);
        }
    }

    private void setWheelPower(double power) {
        double p = LimelightAim.SHOOTER_INVERT ? -power : power;
        if (shooterA != null) shooterA.setPower(p);
        if (shooterB != null) shooterB.setPower(LimelightAim.SHOOTER_B_REVERSED ? -p : p);
    }

    private void attachMechanisms() {
        Turret.SERVO_IS_CONTINUOUS = true;
        Turret.MIRROR_B = false;
        Turret.INVERT = false;
        Turret.ONLY = 0;
        turret = Turret.find(hardwareMap);

        try {
            limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
            limelight.pipelineSwitch(PIPELINE);
            limelight.setPollRateHz(20);
            limelight.start();
        } catch (Exception e) {
            limelight = null;
        }

        java.util.TreeSet<String> names = new java.util.TreeSet<>();
        for (String name : hardwareMap.getAllNames(DcMotor.class)) {
            String lower = name.toLowerCase();
            if (lower.contains("shoot")) names.add(name);
            else if (lower.contains("intake")) {
                try { intake = hardwareMap.get(DcMotor.class, name); } catch (Exception ignored) { }
            }
        }
        for (String name : names) {
            DcMotor m;
            try { m = hardwareMap.get(DcMotor.class, name); } catch (Exception e) { continue; }
            if (m == null) continue;
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            if (m instanceof DcMotorEx) {
                ((DcMotorEx) m).setVelocityPIDFCoefficients(CompetitionTeleOp.SHOOTER_KP,
                        CompetitionTeleOp.SHOOTER_KI, CompetitionTeleOp.SHOOTER_KD,
                        CompetitionTeleOp.SHOOTER_KF);
            }
            if (shooterA == null) shooterA = m;
            else if (shooterB == null) { shooterB = m; break; }
        }
    }

    // ---- path driving ----

    private void followNextLeg() {
        if (legIndex >= legs.length) { state = "DONE"; return; }
        // Ramp once, on the first leg only. Re-ramping dropped power to 0.05 for the second leg,
        // which is why the turn into parking crawled.
        android.util.Log.i("AUTO_LEG", String.format("leg %d start pose x=%.1f y=%.1f h=%.0f",
                legIndex + 1, follower.getPose().getX(), follower.getPose().getY(),
                Math.toDegrees(follower.getPose().getHeading())));
        if (legIndex == 0) Ramp.reset();
        follower.followPath(legs[legIndex], true);
        state = "LEG " + (legIndex + 1) + "/" + legs.length;
        legTimer.resetTimer();
    }

    private void startDriving() {
        phase = Phase.DRIVE;
        if (intake != null) intake.setPower(0);
        if (turret != null) turret.setPower(0);
        setWheelPower(0);
        legIndex = 0;
        state = "DRIVING";
        followNextLeg();
    }

    @Override
    public void init() {
        legTimer = new Timer();
        autoTimer = new Timer();
        phaseTimer = new Timer();

        ShooterCalc.DIST_K = isBlue() ? 3.57 : ShooterCalc.DIST_K_RED;

        follower = Constants.createFollower(hardwareMap);
        buildPaths();
        follower.setStartingPose(startPose);
        attachMechanisms();
        aim.reset();
        aim.zeroAngle();                   // turret must be parked backwards at init

        telemetry.addData("auto", autoName());
        telemetry.addData("alliance", isBlue() ? "BLUE (mirrored)" : "RED");
        telemetry.addData("legs", legs.length);
        telemetry.addData("opens with a shot", shootsFirst());
        telemetry.addData("turret", turret == null ? "NOT FOUND" : turret.describe());
        telemetry.addData("limelight", limelight == null ? "missing" : "ok");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        Ramp.apply(follower);
        follower.update();
        telemetry.addData("auto", autoName());
        telemetry.addData("start", String.format("%.1f, %.1f @ %.0f",
                startPose.getX(), startPose.getY(), Math.toDegrees(startPose.getHeading())));
        telemetry.addData("x / y", "%.1f / %.1f", follower.getPose().getX(), follower.getPose().getY());
        telemetry.update();
    }

    @Override
    public void start() {
        autoTimer.resetTimer();
        phaseTimer.resetTimer();
        timedOut = false;
        if (waitForTagS() > 0) {
            phase = Phase.WAIT_TAG;
            phaseTimer.resetTimer();
            aim.reset();
            aim.zeroAngle();          // turret parked backwards
            state = "WAITING for hive tag";
        } else if (shootsFirst()) {
            phase = Phase.AIM;
            state = "AIMING";
        } else {
            startDriving();
        }
    }

    @Override
    public void loop() {
        follower.update();
        readHive();

        switch (phase) {
            case WAIT_TAG: {
                if (turret != null) turret.setPower(0);
                setWheelPower(0);
                if (intake != null) intake.setPower(0);

                if (haveTag) {
                    phase = Phase.AIM;
                    phaseTimer.resetTimer();
                    state = "TAG SEEN - aiming";
                    android.util.Log.i("AUTO_SHOT", "hive tag seen at " + autoTimer.getElapsedTimeSeconds() + " s");
                } else if (phaseTimer.getElapsedTimeSeconds() >= waitForTagS()) {
                    android.util.Log.i("AUTO_SHOT", "no hive tag in " + waitForTagS() + " s - driving only");
                    startDriving();
                } else {
                    state = String.format("WAITING for tag (%.1f / %.0f s)",
                            phaseTimer.getElapsedTimeSeconds(), waitForTagS());
                }
                break;
            }

            case AIM: {
                // tx - offset: a positive offset settles with the tag slightly right of centre,
                // which points the barrel slightly LEFT of the tag (nudges shots off the right edge).
                if (turret != null && haveTag) turret.setPower(aim.update(tx - autoAimOffsetDeg(), true));
                else if (turret != null) turret.setPower(0);

                double wanted = haveTag && range > 0
                        ? ShooterCalc.rpmForDistance(range) + autoRpmTrim()
                        : Double.NaN;
                if (!Double.isNaN(wanted)) {
                    wanted = Math.min(wanted, CompetitionTeleOp.SHOOTER_MAX_RPM);
                }
                if (!Double.isNaN(wanted)) setWheelRpm(wanted);
                else setWheelPower(AUTO_SHOT_POWER);      // 0.64 fallback, no camera

                boolean wheelReady = Double.isNaN(wanted)
                        || Math.abs(wheelRpm() - wanted) <= WHEEL_READY_RPM;
                boolean turretReady = haveTag
                        && Math.abs(tx - autoAimOffsetDeg()) <= TURRET_READY_DEG;
                boolean timedOutAim = phaseTimer.getElapsedTimeSeconds() > AIM_TIMEOUT_S;

                if (wheelReady && turretReady) {
                    phase = Phase.FIRE;
                    phaseTimer.resetTimer();
                    state = "FIRING";
                } else if (timedOutAim) {
                    if (haveTag) {
                        phase = Phase.FIRE;           // saw the hive but never settled: still fire
                        phaseTimer.resetTimer();
                        state = "FIRING (aim timeout)";
                    } else {
                        startDriving();               // never saw a tag: do not feed blind
                    }
                }
                break;
            }

            case FIRE: {
                if (turret != null) turret.setPower(aim.stop());   // hold where it is
                if (intake != null) intake.setPower(FEED_POWER);
                if (phaseTimer.getElapsedTimeSeconds() > FIRE_S) {
                    startDriving();
                }
                break;
            }

            case DRIVE:
            default: {
                Ramp.apply(follower);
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
                break;
            }
        }

        long nowMs2 = System.currentTimeMillis();
        if (nowMs2 - lastPosLogMs > 1000) {
            lastPosLogMs = nowMs2;
            android.util.Log.i("AUTO_POS", String.format(
                    "phase=%s leg=%d x=%.1f y=%.1f h=%.0f busy=%s state=%s",
                    phase, legIndex, follower.getPose().getX(), follower.getPose().getY(),
                    Math.toDegrees(follower.getPose().getHeading()), follower.isBusy(), state));
        }

        telemetry.addData("auto", autoName());
        telemetry.addData("phase", phase);
        telemetry.addData("state", state);
        telemetry.addData("range / tx", "%.1f in / %.1f deg", range, tx);
        telemetry.addData("wheel rpm", "%.0f", wheelRpm());
        telemetry.addData("elapsed s", "%.1f", autoTimer.getElapsedTimeSeconds());
        telemetry.addData("x / y", "%.1f / %.1f", follower.getPose().getX(), follower.getPose().getY());
        telemetry.addData("heading", "%.0f", Math.toDegrees(follower.getPose().getHeading()));
        telemetry.addData("busy", follower.isBusy());
        telemetry.update();
    }

    @Override
    public void stop() {
        if (follower != null) follower.breakFollowing();
        if (turret != null) { turret.setPower(0); turret.stop(); }
        setWheelPower(0);
        if (intake != null) intake.setPower(0);
        if (limelight != null) limelight.stop();
    }
}
