package org.firstinspires.ftc.teamcode.pedroPathing;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import java.util.List;

/**
 * Auto Shot Test — drive, and everything else is hands-off: the turret tracks the red hive and the
 * wheel picks its own speed from the measured distance table.
 *
 *   left stick ............ drive            right stick X ......... turn
 *   RIGHT TRIGGER (hold) .. shoot: wheel spins at the table rpm for the measured range
 *   RIGHT BUMPER .......... wheel reverse (clear a jam)
 *   LEFT TRIGGER .......... feed             LEFT BUMPER ........... feed reverse
 *   A ..................... re-zero the turret angle (park it pointing backwards first)
 *   X ..................... auto turret aim on/off
 *   dpad left / right ..... manual turret jog when auto aim is off
 *
 * Red hive only for now. Everything of interest is on telemetry: range, the rpm the table asks
 * for, the rpm the wheel is actually holding, and where the turret thinks it is.
 */
@Configurable
@TeleOp(name = "Auto Shot Test", group = "Vision")
public class AutoShotTest extends OpMode {

    // ---- Limelight / red hive only ----
    public static String LIMELIGHT_NAME = "limelight";
    public static int PIPELINE = 1;
    public static int[] HIVE_TAGS = {30, 31, 32, 33, 34, 35, 36, 37};   // red hive, both pairs; aim at the MIDPOINT
    public static double MAX_STALE_MS = 150;
    /** Smoothing on the measured range so the wheel cannot chase a one-frame jump. */
    public static double RANGE_FILTER = 0.25;

    // ---- Drive ----
    public static double MAX_DRIVE_POWER = 0.90;
    public static double STICK_DEADBAND = 0.06;
    public static double RAMP_PER_SECOND = 2.0;

    // ---- Turret ----
    public static double AIM_OFFSET_DEG = 0;
    /** While shooting, hold still inside this error band (vibration would otherwise walk it). */
    public static double SHOT_HOLD_DEG = 6.0;
    public static boolean AUTO_AIM = true;

    // ---- Shooter ----
    public static double SHOOT_MIN_RANGE_IN = 45;
    public static double SHOOT_MAX_RANGE_IN = 120;
    public static double MIN_RPM = 1500;
    public static double MAX_RPM = 3400;
    public static double REVERSE_POWER = -0.5;
    /** Full power until the wheel is this far below the target, then closed loop takes over. */
    public static boolean SPINUP_BOOST = true;
    public static double SPINUP_BOOST_RPM = 900;   // hand over EARLY: full power overshoots a flywheel
    /** Above the target by this much, cut power so the wheel coasts DOWN instead of waiting. */
    public static boolean SPINDOWN_BRAKE = true;
    public static double SPINDOWN_BRAKE_RPM = 60;
    public static double SPINDOWN_BRAKE_POWER = -0.60;   // ceiling for the proportional brake
    /** dpad up/down trim on the table rpm, per press. */
    public static double TRIM_RPM = 20;
    public static boolean VOLTAGE_COMP = true;
    public static double NOMINAL_VOLTAGE = 13.0;

    // ---- Feeder ----
    public static double FEED_POWER = 1.0;
    public static double REVERSE_FEED_POWER = -0.6;
    public static double TRIGGER_DEADBAND = 0.15;
    /** Feeding still works without the wheel on speed, for clearing a jam / testing the feeder. */
    public static boolean REVERSE_FEED_ALLOWED_ANYTIME = true;

    // ---- Ready signals ----
    /** Wheel counts as on speed within this many rpm of the table number. */
    public static double READY_RPM = 120;
    /** Turret counts as on target within this many degrees of tx. */
    public static double TURRET_READY_DEG = 2.5;
    /** 0 = never beep again for that condition until it goes false. */
    public static int BEEP_MS = 140;

    private Limelight3A limelight;
    private Turret turret;
    private final TurretAim aim = new TurretAim();
    private DcMotor shooterA, shooterB, intake;
    // Drive motors by their REAL corners (the config names do not match: see AGENT_NOTES).
    private DcMotor fl, fr, bl, br;
    private double flSign = -1, frSign = 1, blSign = 1, brSign = 1;

    private double tx, ty, ta;
    private double hiveTa;
    private int tagId = -1;
    private int tagCount;
    private boolean haveTag;
    private long lastSeenMs;
    private double rawRange = -1, smoothRange = -1;

    private double slewF, slewS, slewT;
    private double batteryVoltage = 12.5;
    private long lastLogMs;

    private boolean wheelReady, turretReady, feedBlockedLogged;
    private double trimRpm;
    private boolean wheelBeeped, turretBeeped;
    private long spinupStartMs, lastSpinupMs;
    private android.media.ToneGenerator tone;

    @Override
    public void init() {
        ShooterCalc.DIST_K = ShooterCalc.DIST_K_RED;      // red hive only
        Turret.SERVO_IS_CONTINUOUS = true;
        Turret.MIRROR_B = false;
        Turret.INVERT = false;
        Turret.ONLY = 0;

        attachDrive();
        turret = Turret.find(hardwareMap);

        try {
            limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
            limelight.pipelineSwitch(PIPELINE);
            limelight.setPollRateHz(20);
            limelight.start();
        } catch (Exception e) {
            limelight = null;
        }

        attachShooters();
        attachIntake();

        try {
            tone = new android.media.ToneGenerator(android.media.AudioManager.STREAM_MUSIC, 90);
        } catch (Exception e) {
            tone = null;                     // no audio device on a Control Hub; rumble still works
        }

        telemetry.addData("limelight", limelight == null ? "missing" : "ok");
        telemetry.addData("turret", turret == null ? "NOT FOUND" : turret.describe());
        telemetry.addData("shooter", (shooterA == null ? "none" : shooterA.getDeviceName())
                + " / " + (shooterB == null ? "none" : shooterB.getDeviceName()));
        telemetry.addData("feeder", intake == null ? "not found" : intake.getDeviceName());
        telemetry.addData("hive tags", java.util.Arrays.toString(HIVE_TAGS));
        telemetry.addData("shot table", java.util.Arrays.deepToString(ShooterCalc.TABLE));
        telemetry.update();
    }

    @Override
    public void start() {
        aim.reset();
        aim.zeroAngle();               // turret must be parked backwards
        lastLogMs = 0;
    }

    @Override
    public void loop() {
        long nowNano = System.nanoTime();
        double dt = lastLoopNs == 0 ? 0.02 : Math.min((nowNano - lastLoopNs) / 1e9, 0.1);
        lastLoopNs = nowNano;

        readBattery();
        readTags();

        boolean fresh = haveTag && System.currentTimeMillis() - lastSeenMs < MAX_STALE_MS;
        boolean shotHeld = gamepad1.right_trigger > TRIGGER_DEADBAND;
        boolean onTarget = Math.abs(tx - AIM_OFFSET_DEG) <= SHOT_HOLD_DEG;

        // ---- drive ----
        double f = deadband(-gamepad1.left_stick_y);
        double s = deadband(-gamepad1.left_stick_x);
        double t = deadband(-gamepad1.right_stick_x);
        double step = RAMP_PER_SECOND * dt;
        slewF = slew(slewF, clamp(f, -MAX_DRIVE_POWER, MAX_DRIVE_POWER), step);
        slewS = slew(slewS, clamp(s, -MAX_DRIVE_POWER, MAX_DRIVE_POWER), step);
        slewT = slew(slewT, clamp(t, -MAX_DRIVE_POWER, MAX_DRIVE_POWER), step);
        drive(slewF, slewS, slewT);

        // ---- turret ----
        if (gamepad1.aWasPressed()) aim.zeroAngle();      // park it backwards first
        if (gamepad1.xWasPressed()) AUTO_AIM = !AUTO_AIM;

        double turretPower = 0;
        boolean holding = shotHeld && onTarget && fresh;
        if (turret != null) {
            if (gamepad1.dpad_left) turretPower = aim.manual(-1);
            else if (gamepad1.dpad_right) turretPower = aim.manual(1);
            else if (holding) { aim.stop(); turretPower = 0; }     // on target and shooting: sit still
            else if (AUTO_AIM && fresh) turretPower = aim.update(tx - AIM_OFFSET_DEG, true);
            else turretPower = 0;
            turret.setPower(turretPower);
        }

        // ---- shooter: speed comes from the distance table, nothing to dial ----
        double wantedRpm = Double.NaN;
        if (shootable()) {
            wantedRpm = clamp(ShooterCalc.rpmForDistance(smoothRange) + trimRpm, MIN_RPM, MAX_RPM);
        }
        // manual trim so a correction does not need a rebuild
        if (gamepad1.dpad_up) trimRpm += TRIM_RPM;
        if (gamepad1.dpad_down) trimRpm -= TRIM_RPM;
        double wheelRpm = wheelRpm();
        if (shotHeld) {
            if (spinupStartMs == 0) spinupStartMs = System.currentTimeMillis();
            if (!Double.isNaN(wantedRpm)) setWheelRpm(wantedRpm);
            else setWheelPower(0.60);            // no range: a sane default rather than nothing
        } else if (gamepad1.right_bumper) {
            setWheelPower(REVERSE_POWER);
        } else {
            setWheelPower(0);
        }

        // ---- ready signals ----
        wheelReady = shotHeld && !Double.isNaN(wantedRpm) && wheelRpm > 500
                && Math.abs(wheelRpm - wantedRpm) <= READY_RPM;
        turretReady = AUTO_AIM && fresh && Math.abs(tx - AIM_OFFSET_DEG) <= TURRET_READY_DEG
                && !aim.atLimit();

        if (!shotHeld) {                        // released: arm the signals again, forget the timer
            wheelBeeped = false;
            spinupStartMs = 0;
        }
        if (wheelReady && !wheelBeeped) {
            wheelBeeped = true;
            lastSpinupMs = spinupStartMs == 0 ? 0 : System.currentTimeMillis() - spinupStartMs;
            beep(false);
            android.util.Log.i("AUTOSHOT", String.format("WHEEL READY rpm=%.0f target=%.0f spinup_ms=%d",
                    wheelRpm, wantedRpm, lastSpinupMs));
        }
        if (!turretReady) turretBeeped = false;
        if (turretReady && !turretBeeped) {
            turretBeeped = true;
            beep(true);
            android.util.Log.i("AUTOSHOT", String.format("TURRET READY tx=%.1f angle=%.0f", tx, aim.angleDeg()));
        }

        // ---- feeder ----
        boolean wheelOnSpeed = !Double.isNaN(wantedRpm) && wheelRpm > 500
                && Math.abs(wheelRpm - wantedRpm) <= READY_RPM;
        boolean feedReady = REVERSE_FEED_ALLOWED_ANYTIME || wheelOnSpeed || gamepad1.left_bumper;
        double feed = 0;
        if (gamepad1.left_bumper) feed = REVERSE_FEED_POWER;
        else if (gamepad1.left_trigger > TRIGGER_DEADBAND && feedReady) feed = FEED_POWER * gamepad1.left_trigger;
        else if (gamepad1.left_trigger > TRIGGER_DEADBAND && !feedBlockedLogged) {
            feedBlockedLogged = true;
            android.util.Log.i("AUTOSHOT", String.format("FEED BLOCKED wheel=%.0f want=%.0f (needs +-%.0f)",
                    wheelRpm, wantedRpm, READY_RPM));
        }
        if (gamepad1.left_trigger <= TRIGGER_DEADBAND) feedBlockedLogged = false;
        if (intake != null) intake.setPower(feed);

        // ---- telemetry ----
        telemetry.addLine("---- AIM ----");
        telemetry.addData("range in", "%.1f  (tag %d, %d tags, %s)", smoothRange, tagId, tagCount,
                fresh ? "fresh" : "STALE");
        telemetry.addData("tx / ty", "%.1f / %.1f", tx, ty);
        telemetry.addData("turret", "%s  angle %.0f / +/-%.0f%s", AUTO_AIM ? "AUTO" : "MANUAL",
                aim.angleDeg(), TurretAim.LIMIT_DEG, aim.atLimit() ? "  AT STOP" : "");
        telemetry.addData("shot hold", holding ? "HOLDING STILL" : (shotHeld ? "aiming" : "-"));
        telemetry.addLine("---- SHOT ----");
        telemetry.addData("table rpm", "%.0f", wantedRpm);
        telemetry.addData("wheel rpm now", "%.0f%s", wheelRpm, wheelReady ? "   << READY >>" : "");
        telemetry.addData("turret ready", turretReady ? "READY" : "-");
        if (lastSpinupMs > 0) telemetry.addData("last spin-up", "%d ms", lastSpinupMs);
        telemetry.addData("shooter power", "%.2f", shotHeld ? lastWheelPower : 0);
        telemetry.addData("feeding", "%.2f", feed);
        telemetry.addData("battery", "%.1f V", batteryVoltage);
        telemetry.addLine("RT=shoot RB=reverse LT=feed LB=feed rev A=zero turret X=auto aim");
        telemetry.update();

        long nowMs = System.currentTimeMillis();
        if (nowMs - lastLogMs > 1000) {
            lastLogMs = nowMs;
            android.util.Log.i("AUTOSHOT", String.format(
                    "range=%.1f tags=%d ids=%s fresh=%s tx=%.1f turret=%.0f table_rpm=%.0f wheel=%.0f shot=%s V=%.1f",
                    smoothRange, Math.abs(tagId), java.util.Arrays.toString(HIVE_TAGS), fresh, tx,
                    aim.angleDeg(), wantedRpm, wheelRpm, shotHeld, batteryVoltage));
        }
    }

    // ---- helpers ----

    /**
     * Ready signal. The Control Hub has no speaker, so the reliable channel is the gamepad:
     * one blip = wheel on speed, two blips = turret on target. A tone is attempted too, in case
     * audio is routed out of the hub.
     */
    private void beep(boolean turret) {
        try {
            if (turret) gamepad1.rumbleBlips(2);
            else gamepad1.rumble(BEEP_MS);
        } catch (Exception ignored) { }
        if (tone != null) {
            try {
                tone.startTone(turret ? android.media.ToneGenerator.TONE_PROP_BEEP2
                        : android.media.ToneGenerator.TONE_PROP_BEEP, BEEP_MS);
            } catch (Exception ignored) { }
        }
    }

    /**
     * Mecanum drive straight to the four motors, no odometry needed.
     *
     * The config names do not match the physical corners (verified with the Motor Direction Test):
     * front_left_motor = FRONT-LEFT (reverse), front_right_motor = BACK-LEFT, back_left_motor =
     * FRONT-RIGHT, back_right_motor = BACK-RIGHT.
     */
    private void drive(double forward, double strafe, double turn) {
        // robot-centric mecanum: strafe positive = right, turn positive = CCW
        setPower(fl, flSign * (forward - strafe - turn));
        setPower(fr, frSign * (forward + strafe + turn));
        setPower(bl, blSign * (forward + strafe - turn));
        setPower(br, brSign * (forward - strafe + turn));
    }

    private void setPower(DcMotor m, double p) {
        if (m != null) m.setPower(clamp(p, -1, 1));
    }

    private void attachDrive() {
        fl = motorOrNull("front_left_motor");
        bl = motorOrNull("front_right_motor");
        fr = motorOrNull("back_left_motor");
        br = motorOrNull("back_right_motor");
    }

    private DcMotor motorOrNull(String name) {
        try {
            DcMotor m = hardwareMap.get(DcMotor.class, name);
            if (m != null) m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            return m;
        } catch (Exception e) {
            return null;
        }
    }

    private boolean shootable() {
        return smoothRange >= SHOOT_MIN_RANGE_IN && smoothRange <= SHOOT_MAX_RANGE_IN
                && !Double.isNaN(ShooterCalc.rpmForDistance(smoothRange));
    }

    private void readBattery() {
        try {
            if (hardwareMap.voltageSensor != null && hardwareMap.voltageSensor.iterator().hasNext()) {
                batteryVoltage = hardwareMap.voltageSensor.iterator().next().getVoltage();
            }
        } catch (Exception ignored) { }
    }

    private void readTags() {
        if (limelight == null) { haveTag = false; return; }
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) { haveTag = false; return; }
        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (tags == null || tags.isEmpty()) { haveTag = false; return; }

        // Aim at the MIDPOINT of every visible hive tag, not at whichever one is closest:
        // locking one tag points the barrel at the far-left or far-right edge of the hive.
        hiveTa = 0;
        tagCount = 0;
        double sumTx = 0, sumTy = 0, sumTa = 0;
        for (LLResultTypes.FiducialResult t : tags) {
            for (int id : HIVE_TAGS) {
                if (t.getFiducialId() == id) {
                    tagCount++;
                    sumTx += t.getTargetXDegrees();
                    sumTy += t.getTargetYDegrees();
                    sumTa += t.getTargetArea();
                    break;
                }
            }
        }
        if (tagCount == 0) { haveTag = false; return; }

        tx = sumTx / tagCount;
        ty = sumTy / tagCount;
        ta = sumTa / tagCount;
        hiveTa = ta;                       // mean area -> range to the middle of the hive
        tagId = -tagCount;                 // negative = averaged over n tags (same convention as the TeleOp)
        lastSeenMs = System.currentTimeMillis();
        haveTag = true;

        rawRange = ShooterCalc.distanceFromArea(hiveTa);
        smoothRange = (smoothRange <= 0 || rawRange <= 0) ? rawRange
                : smoothRange + RANGE_FILTER * (rawRange - smoothRange);
    }

    private double lastWheelPower;

    private void setWheelPower(double power) {
        lastWheelPower = power;
        double scaled = VOLTAGE_COMP && batteryVoltage > 10 && power > 0.05
                ? clamp(power * NOMINAL_VOLTAGE / batteryVoltage, -1, 1) : power;
        double p = LimelightAim.SHOOTER_INVERT ? -scaled : scaled;
        if (shooterA != null) shooterA.setPower(p);
        if (shooterB != null) shooterB.setPower(LimelightAim.SHOOTER_B_REVERSED ? -p : p);
    }

    /** Closed loop on the motor encoder: wheel rpm -> motor rpm -> motor ticks/s. */
    private void setWheelRpm(double rpm) {
        double measured = wheelRpm();
        // The velocity loop accelerates gently and does not brake. Drive the wheel to the target
        // from both sides: full power below, power cut (or a light reverse) above. Inertia is most
        // of the delay, so only breaking out of the loop shortens it.
        if (SPINUP_BOOST && measured < rpm - SPINUP_BOOST_RPM) {
            setWheelPower(1.0);
            return;
        }
        if (SPINDOWN_BRAKE && measured > rpm + SPINDOWN_BRAKE_RPM) {
            // Proportional brake: 1 % power per 25 rpm over, capped. A fixed step chatters.
            setWheelPower(clamp(-(measured - rpm) / 2500.0, SPINDOWN_BRAKE_POWER, 0));
            return;
        }
        lastWheelPower = 0;
        double motorRpm = rpm / Math.max(0.01, CompetitionTeleOp.SHOOTER_WHEEL_PER_MOTOR);
        double ticks = motorRpm * CompetitionTeleOp.SHOOTER_MOTOR_CPR / 60.0;
        DcMotorEx a = shooterA instanceof DcMotorEx ? (DcMotorEx) shooterA : null;
        DcMotorEx b = shooterB instanceof DcMotorEx ? (DcMotorEx) shooterB : null;
        if (a == null) { setWheelPower(rpm / CompetitionTeleOp.SHOOTER_RPM_AT_FULL_POWER); return; }
        a.setVelocity(LimelightAim.SHOOTER_INVERT ? -ticks : ticks);
        if (b != null) {
            double bt = LimelightAim.SHOOTER_B_REVERSED
                    ? (LimelightAim.SHOOTER_INVERT ? ticks : -ticks)
                    : (LimelightAim.SHOOTER_INVERT ? -ticks : ticks);
            b.setVelocity(bt);
        }
    }

    private double wheelRpm() {
        DcMotor enc = shooterB != null ? shooterB : shooterA;
        if (!(enc instanceof DcMotorEx)) return 0;
        double ticks = Math.abs(((DcMotorEx) enc).getVelocity());
        return ticks * 60.0 / CompetitionTeleOp.SHOOTER_MOTOR_CPR
                * CompetitionTeleOp.SHOOTER_WHEEL_PER_MOTOR;
    }

    private void attachShooters() {
        java.util.TreeSet<String> names = new java.util.TreeSet<>();
        for (String name : hardwareMap.getAllNames(DcMotor.class)) {
            if (name.toLowerCase().contains("shoot")) names.add(name);
        }
        for (String name : names) {
            DcMotor m;
            try { m = hardwareMap.get(DcMotor.class, name); } catch (Exception e) { continue; }
            if (m == null) continue;
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            if (m instanceof DcMotorEx) {
                DcMotorEx e = (DcMotorEx) m;
                e.setVelocityPIDFCoefficients(CompetitionTeleOp.SHOOTER_KP, CompetitionTeleOp.SHOOTER_KI,
                        CompetitionTeleOp.SHOOTER_KD, CompetitionTeleOp.SHOOTER_KF);
            }
            if (shooterA == null) shooterA = m;
            else if (shooterB == null) { shooterB = m; break; }
        }
    }

    private void attachIntake() {
        for (String name : hardwareMap.getAllNames(DcMotor.class)) {
            if (name.toLowerCase().contains("intake")) {
                try { intake = hardwareMap.get(DcMotor.class, name); } catch (Exception ignored) { }
                break;
            }
        }
    }

    private double deadband(double v) {
        return Math.abs(v) < STICK_DEADBAND ? 0 : v;
    }

    private static double slew(double current, double target, double maxStep) {
        return current + clamp(target - current, -maxStep, maxStep);
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    private long lastLoopNs;

    @Override
    public void stop() {
        drive(0, 0, 0);
        if (turret != null) turret.stop();
        if (shooterA != null) shooterA.setPower(0);
        if (shooterB != null) shooterB.setPower(0);
        if (intake != null) intake.setPower(0);
        if (limelight != null) limelight.stop();
    }
}
