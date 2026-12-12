package org.firstinspires.ftc.teamcode.pedroPathing;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.List;

/**
 * Competition TeleOp — the shared engine behind RedTeleOp and BlueTeleOp.
 *
 * TWO GAMEPADS, SPLIT BY JOB (this is deliberate; do not re-merge them):
 *   gamepad 1 = OPERATOR (shooting only)   START + A   (PS4 pad: Options + Cross)
 *   gamepad 2 = DRIVER   (movement only)   START + B   (PS4 pad: Options + Circle)
 *
 * If a pad is unplugged it must be re-designated on the Driver Station (START + A / START + B),
 * and its sticks must be centred while it connects or the neutral calibration is wrong.
 *
 * Operator (gamepad 1) — turret, shooter, intake. No driving.
 *   right trigger (hold) .. shoot AND feed: wheel at the table rpm, feeder auto-runs once on speed
 *   right bumper .......... flywheel reverse (clear a jam)
 *   left trigger .......... intake (load discs; feeder manual)   left bumper .. intake reverse
 *   dpad down / up ........ shot trim: down = too short = more rpm, up = too long
 *   dpad left / right ..... turret manual jog (auto aim otherwise)
 *   left stick click ...... re-zero turret angle (park it pointing backwards first)
 *   A ..................... turret rate calibration (1 s spin, logs TURRET_CAL rate=deg/s)
 *   Y ..................... movement-only mode (mechanisms off)
 *   X ..................... shooting-only mode (drivetrain off)
 *
 * Driver (gamepad 2) — movement only. No shooting, no turret.
 *   left stick ............ forward / strafe        right stick X ....... turn
 *   A ..................... speed DOWN   100% -> 50% -> 10% -> 100%
 *   B ..................... speed UP      10% -> 50% -> 100% -> 10%
 *   X ..................... RELOCALISE: "I am at the parking-zone start" (pose + turret + aim)
 *   Y ..................... LEARN HIVE: logs the pose/bearing needed to bake FieldMap's hive point
 *
 * Speed paddles scale the drivetrain only, never the turret, intake or flywheel.
 *
 * The REV USB PS4 Compatible Gamepad's M1/M2 buttons are NOT separate buttons: they report as
 * whatever they are remapped to, and by default M1 = Circle (b) and M2 = Cross (a). If you remap
 * M1/M2 to D-pad up/down instead, set PADDLES_ARE_DEFAULT_M_BUTTONS = false.

 */
@Configurable
public class CompetitionTeleOp extends OpMode {   // engine only: RedTeleOp / BlueTeleOp are the entries

    // ---- Limelight ----
    public static String LIMELIGHT_NAME = "limelight";
    public static int PIPELINE = 1;
    public static int TARGET_TAG_ID = 0;          // 0 = biggest tag wins
    public static double MAX_STALE_MS = 150;

    // ---- Drive (same feel as PID Drive TeleOp) ----
    public static double STICK_DEADBAND = 0.06;

    /**
     * Belt-safe ramp: 0 -> full power takes this long. The tuning OpModes use the same idea
     * (Tuning.RAMP_SECONDS). 1 s was still slipping on strafe and turn, so this is slower.
     * Raise it if belts still slip, lower it if the robot feels lazy.
     */
    public static double RAMP_SECONDS = 2.0;

    /** Hard ceiling on drivetrain power, on top of the paddle level. Belts slip near 100%. */
    public static double MAX_DRIVE_POWER = 0.45;   // hard speed cap

    // ---- Exponential throttle ramp: hold the stick and power climbs 0.1 -> 0.8 over 6 s ----
    public static boolean EXP_RAMP_ENABLED = false;   // no throttle build-up
    /** Where the ramp starts, as a fraction of the driver's stick. */
    public static double RAMP_START = 0.05;   // starts very soft, still reaches 0.80 at RAMP_TIME_S
    /** Where the ramp tops out. */
    public static double RAMP_END = 0.80;
    /** Seconds to go from RAMP_START to RAMP_END. */
    public static double RAMP_TIME_S = 6.0;   // 0.10 -> 0.80 in six seconds
    /** Zero the drive if the Driver Station has not sent a gamepad packet this long (ms). */
    public static boolean STALE_INPUT_STOP = false;   // off until timestamp units are proven
    public static double GAMEPAD_STALE_MS = 300;
    /** Turn the soft-start ramp back on if the belts start slipping. Off = direct stick. */
    public static boolean DRIVE_SLEW_ENABLED = true;    // smoothing only: 30/s both ways = 33 ms
    /** Power per second when the stick moves AWAY from zero: 4.0 reaches full in 0.25 s. */
    public static double DRIVE_RAMP_UP_PER_SEC = 3.0;    // 0.45 cap reached in ~150 ms
    /** Power per second when the stick returns or reverses: 18.0 stops in ~60 ms. */
    public static double DRIVE_RAMP_DOWN_PER_SEC = 6.0;    // release in ~75 ms, no coast
    /** Sticks idle this long resets the ramp. */
    public static double RAMP_RESET_MS = 300;
    // Heading PID and straight-line lock were REMOVED 2026-11-21: drivers want raw stick control.
    // If they are ever wanted back, restore the constants and the block from git history.

    /** Speed paddle steps, smallest first. */
    /** Kept for compatibility only: the driver no longer selects a speed, it is always full. */

    /**
     * True: M1/M2 are at their REV defaults, so right paddle arrives as Circle (b) and the
     * left one as Cross (a). False: they were remapped to D-pad up/down.
     */
    public static boolean PADDLES_ARE_DEFAULT_M_BUTTONS = true;

    // ---- Mechanisms ----
    public static String INTAKE_NAME = "intakeMotor";
    public static double INTAKE_POWER = 1.0;

    // ---- Intake current protection ----
    /** Amps that count as jammed. A free-running 5202 intake draws ~1-3 A; a jam spikes to 8+. */
    public static double INTAKE_CURRENT_LIMIT_A = 6.0;
    /** Must stay above the limit this long before tripping, so a startup spike does not count. */
    public static double INTAKE_TRIP_HOLD_MS = 200;
    /** A running feeder draws at least this much. Below it, the motor is not being powered. */
    public static double INTAKE_IDLE_CURRENT_A = 0.15;
    /** Commanded but drawing nothing for this long means dead plug/port, ms. */
    public static double INTAKE_DEAD_MS = 400;
    /** After tripping, stay off this long even after the button is released. */
    public static double INTAKE_TRIP_COOLDOWN_MS = 1500;
    public static double INTAKE_REVERSE_POWER = -1.0;
    public static double TRIGGER_DEADBAND = 0.15;

    public enum ShootMode {
        /** Flywheel power follows the trigger (testing). */
        TRIGGER,
        /** Limelight range -> ShooterCalc.TABLE wheel RPM, held closed loop on the encoder. */
        RANGE_TABLE,
        /** Limelight range -> fixed-hood projectile estimate. Works with only DIST_K set. */
        RANGE_BALLISTIC,
        /** Limelight range -> table value used as open-loop POWER (only if the encoder dies). */
        RANGE_POWER
    }
    public static ShootMode SHOOT_MODE = ShootMode.RANGE_TABLE;

    /** Hive tags used for the distance and the aim midpoint. */
    public static int[] BLUE_HIVE_TAGS = {38, 39, 40, 41, 42, 43, 44, 45};   // 38-41 one side, 42-45 the other
    public static int[] RED_HIVE_TAGS = {30, 31, 32, 33, 34, 35, 36, 37};    // 30-33 one side, 34-37 the other
    public enum Alliance { BLUE, RED }
    public static Alliance ALLIANCE = Alliance.BLUE;            // blue loading zone start
    /** If no alliance tag is in view, still lock onto whatever AprilTag is there. */
    public static boolean LOCK_ANY_TAG = true;
    /** Wait this long with no alliance tag before falling back, so the aim cannot flip hives. */
    public static double ANY_FALLBACK_MS = 1000;
    /** Keep aiming at the chosen tag this long after it leaves the frame. */
    public static double LOCK_MS = 2000;
    /** Average every visible tag in the set, so the aim sits between them. */
    /** Average every visible tag in the set, so the aim sits between the hive's tag pairs. */
    public static boolean AIM_AVERAGE_TAGS = true;
    public static int[] HIVE_TAGS = BLUE_HIVE_TAGS;
    /** Aim at the midpoint of the two hive tags instead of one of them. */
    /** Keep a hive tag's last angle this long when it leaves the frame. */
    /** Short on purpose: a 3 s old angle is useless on a turning robot. */

    // ---- Flywheel encoder: goBILDA built-in, incremental, 28 CPR at the MOTOR shaft ----
    /** Counts per revolution of the motor shaft (goBILDA built-in encoder). */
    public static double SHOOTER_MOTOR_CPR = 28.0;
    /**
     * Motor revolutions per WHEEL revolution, i.e. motorPulleyTeeth / wheelPulleyTeeth.
     * Measured as "2:3 or 4" -> 2/3 = 0.667 if the motor pulley is the smaller one.
     * Set to 1.0 to ignore gearing and read motor RPM directly.
     */
    public static double SHOOTER_WHEEL_PER_MOTOR = 2.0 / 3.0;
    /** Closed-loop flywheel speed. Auto-disables when the encoders report nothing. */
    public static boolean SHOOTER_USE_ENCODER = true;
    /**
     * Wheel RPM at full power, and the denominator of the whole feed-forward.
     * RE-MEASURED 2026-11-29 from the bench's own PID trace, four weights fitted: holding 2657 rpm
     * took 0.599 power, so full power is ~4430, not the old 3430. With 3430 the feed-forward was
     * 30 % high, the wheel overshot to 3086 on every spin-up and the integrator fought it for 3 s.
     */
    public static double SHOOTER_RPM_AT_FULL_POWER = 4400;

    /**
     * No encoder means no RPM control, so the shot is only repeatable if power is corrected for
     * battery voltage: a sagging pack spins the wheel slower for the same command.
     */
    public static boolean SHOOTER_VOLTAGE_COMP = true;
    /** Pack voltage the table was measured at. Charge to this before measuring shots. */
    public static double SHOOTER_NOMINAL_VOLTAGE = 13.0;
    public static double SHOOTER_MIN_VOLTAGE = 10.0;   // below this, stop trusting the scale
    /** Sanity clamp so a bad range cannot command a silly speed. */
    public static double SHOOTER_MAX_RPM = 3500;   // measured wheel ceiling is ~3430

    // ---- Flywheel velocity loop (REV hub defaults are too soft for a wheel) ----
    public static double SHOOTER_KP = 12.0;
    public static double SHOOTER_KI = 0.4;
    public static double SHOOTER_KD = 0.0;
    public static double SHOOTER_KF = 13.7;   // 32767 / ~2400 ticks/s measured at full power

    /** Keep the turret still inside this error band while the shot button is held (vibration noise). */
    public static double SHOT_HOLD_DEG = 6.0;
    /** The wheel must hold the band this long before it counts as ready (ms). */
    public static double READY_HOLD_MS = 120;
    /**
     * "READY" band for the wheel, rpm. Also the band the FEEDER is gated on.
     * 120 was tighter than the loop holds in practice (wheel sat 135 rpm low and the feeder never
     * opened), so 200 as the driver asked.
     */
    public static double SHOT_READY_RPM = 200;
    /**
     * Never feed unless the wheel is inside SHOT_READY_RPM of the table rpm. Feeding early is a
     * guaranteed miss: the disc leaves at whatever speed the wheel happens to be at.
     */
    public static boolean FEED_REQUIRES_READY = true;
    /**
     * One-finger scoring: holding the shoot trigger also runs the feeder. The feeder is still gated
     * on the wheel and the turret, so this only removes the second button press, not the accuracy
     * check. Left trigger stays manual (load discs without shooting).
     */
    public static boolean AUTO_FEED = true;
    /**
     * Auto-feed needs the turret roughly on the hive too. Without it, holding the trigger while the
     * turret is still swinging dumps discs into the wall - the old two-button flow had the operator
     * watching the FIRE banner, this one does not.
     */
    public static boolean AUTO_FEED_REQUIRES_AIM = true;
    /** Aim window for auto-feed, degrees of tx. Wider than TURRET_READY_DEG so it does not chatter. */
    public static double AUTO_FEED_AIM_DEG = 6.0;
    /**
     * A slow disc always falls short, a fast one only flies long. Gate the feeder on the LOW side
     * only, with a lenient high side: a burst then keeps feeding through a small overspeed instead
     * of stalling the whole magazine on a symmetric band.
     */
    public static boolean FEED_ONE_SIDED = true;
    /** How far ABOVE target still counts as fireable when FEED_ONE_SIDED (rpm). */
    public static double SHOT_READY_OVER_RPM = 120;   // ~18 in of extra range, not a wild miss
    /**
     * Hysteresis on the feeder gate, rpm. The wheel rings roughly +-80 rpm around its target even
     * with nothing passing (logged 2026-11-29: 2486..2743 around 2569), so a single-threshold gate
     * strobes every loop and the feeder stutters instead of running. Open in band, close only on a
     * real excursion past the band by this much.
     */
    public static double FEED_GATE_HYST_RPM = 250;
    /** The feeder must stay on this long before it counts as one disc (debounce, ms). */
    public static double BALL_MIN_MS = 50;
    /** A disc passing the flywheel steals at least this many rpm. */
    public static double FEED_DIP_RPM = 60;
    /** Feeder running this long with no dip means nothing is arriving (belt slip / empty). */
    public static double FEED_NO_DISC_MS = 1200;
    /**
     * Full power while the wheel is this far below target, then the PI takes over. A flywheel has
     * no overshoot problem with a power law: at the target the command equals its own equilibrium.
     */
    public static boolean SPINUP_BOOST = true;
    public static double SPINUP_BOOST_RPM = 250;
    /** How far ahead the boost exit looks, seconds. Bigger = stop short, smaller = overshoot. */
    public static double BOOST_LEAD_S = 0.20;
    /** Ready signal: rumble the pad when the wheel is on speed, and when the turret is locked. */
    public static boolean READY_BEEPS = true;
    public static double TURRET_READY_DEG = 2.5;
    /**
     * Idle spin. FALSE: the wheel runs ONLY while the right trigger is held (driver's call
     * 2026-11-29). Until the robot has a physical gate at the throat, any hands-off spin will
     * eventually drag a staged disc through on its own, so there is no pre-spin.
     * Pad1 BACK flips it at runtime if that ever changes.
     */
    public static boolean AUTO_SHOOT = false;
    /** "Locked" for the idle spin: tx inside this band, degrees. */
    public static double AUTO_SHOOT_LOCK_DEG = 12.0;   // start idling early: spin-up is the bottleneck
    /**
     * Spin-up is the bottleneck, so the wheel must NOT wait for the turret: aiming and spinning are
     * independent axes and running them in series is what made a cycle feel endless. False = keep
     * the wheel at the table rpm as soon as a range exists, however far the turret still has to go.
     */
    public static boolean AUTO_SHOOT_NEEDS_TURRET = true;
    /**
     * Never idle-spin while the drivetrain is moving. A staged disc resting in the throat is pulled
     * through by a spinning flywheel, so a wheel that runs while driving fires discs on its own
     * (seen 2026-11-29: "it starts shooting by itself when it sees the hive").
     */
    public static boolean AUTO_SHOOT_NEEDS_STILL = true;
    /** Sticks below this count as stationary for the idle spin. */
    public static double AUTO_SHOOT_STILL = 0.03;
    /**
     * Keep the wheel spinning this long after the hive leaves the frame. Short on purpose: with
     * AUTO_SHOOT_NEEDS_TURRET the memory only has to cover a dropped frame or two.
     */
    public static double SPIN_MEMORY_MS = 600;
    /** Two tags in frame make the range jump; latch it when the shot starts so speed cannot change. */

    // ---- Live shot trim: dpad DOWN = too short (more power), dpad UP = too high (less) ----
    /** Small on purpose: this is the final fraction of a percent of a shot. */
    public static double SHOT_POWER_TRIM_STEP = 0.004;
    /** Hard cap on accumulated trim so the dpad cannot walk the target to the ceiling (~170 rpm). */
    public static double SHOT_TRIM_MAX = 0.05;
    /** Holding the dpad repeats the trim at this rate (ms). */
    public static double SHOT_TRIM_REPEAT_MS = 90;
    /** Additive offset on top of the table power. Positive = more power = farther. */
    public static double shotPowerTrim = 0;

    public static double SHOOTER_REVERSE_POWER = -0.5;
    public static double SHOOT_FALLBACK_POWER = 0.6;   // used when no range is available

    public static double TURRET_MANUAL_POWER = TurretAim.MANUAL_POWER;

    // ---- Turret rate calibration (gamepad2 X) ----
    /**
     * Spin at TURRET_MANUAL_POWER for TURRET_CAL_SECONDS and read how far the tag moved in the
     * camera. The turret carries the Limelight, so a turret rotation of d degrees changes tx by d.
     * The logged rate is degrees swept per second at full power (deg / (power * seconds)), which
     * is the number TurretAim.DEG_PER_SEC needs.
     */
    public static double TURRET_CAL_SECONDS = 1.0;
    /** Give up (and stop holding power) if no tag is in view this long after the button press. */
    public static double TURRET_CAL_WAIT_MS = 2000;
    public static double TURRET_CAL_DIR = 1;
    private int calPhase;                 // 0 idle, 1 ramping to power, 2 timing
    private long calStartNs, calPhaseStartNs;
    private double calTx0, calTx1, calPower;
    /** Coarse aim from odometry + learned goal position; vision only trims when available. */
    public static boolean USE_FIELD_AIM = true;
    /**
     * Seed the turret's world bearing at match start from the known start pose plus the physically
     * parked (backwards) turret. Without it, field aim does nothing until the first tag is seen -
     * which is exactly the moment the driver is hunting for the hive.
     */
    public static boolean FIELD_AIM_SEED = true;

    // ---- Field frame: where the robot is placed at init, in field inches/degrees ----
    /** Blue loading-zone start. Set these to the real coordinates once measured. */
    public static double START_X = 0;
    public static double START_Y = 0;
    public static double START_HEADING_DEG = 0;

    /** Nudge the odometry pose toward the mapped tag range. Off until RATE is calibrated. */
    public static boolean POSE_CORRECTION = false;
    public static double POSE_CORRECTION_GAIN = 0.2;
    public static double POSE_CORRECTION_MAX_IN = 0.5;
    public static double POSE_CORRECTION_MIN_ERR_IN = 3;

    // ---- Odometry feed-forward: stop the robot's own motion moving the aim point ----
    public static boolean FF_ENABLED = true;
    /** Turret speed at full servo power, deg/s. Measure it; 90 is a placeholder. */
    public static double TURRET_RATE_DEG_PER_SEC = 90;
    /** 1.0 = fully cancel the robot's yaw. Less if it overshoots. */
    public static double FF_YAW_GAIN = 1.0;
    /** 1.0 = fully cancel the sideways drift of the target bearing. */
    public static double FF_LAT_GAIN = 1.0;
    public static double FF_MAX_POWER = 0.20;
    /** Flip if the compensation makes the error worse instead of better. */
    public static double FF_SIGN = 1;

    /** Lost-target sweep. */
    /**
     * Camera-to-barrel angle. Aim until tx equals this instead of 0, so the CAMERA can be
     * mounted off to the side while the SHOOTER points where it should. 0 = camera is parallel
     * to the barrel (or mounted on the turret along the barrel).
     */
    public static double AIM_OFFSET_DEG = 0;

    private enum Mode { NORMAL, MOVE_ONLY, SHOOT_ONLY }


    private Limelight3A limelight;
    private Turret turret;
    private final TurretAim aim = new TurretAim();
    private final FieldAim fieldAim = new FieldAim();
    private long sweepStartMs;
    private double searchDir = 1;
    private long lastFrameMs;
    private double prevHeadingRad, prevX, prevY;
    private long prevPoseNs;
    private double ffPower;
    private double yawRateDeg;
    private Follower follower;
    private DcMotor shooterA, shooterB, intake;
    private DcMotorEx intakeEx;
    private boolean intakeTripped;
    private long intakeOverSinceMs, intakeTripMs;
    private double intakeCurrentA;

    private Mode mode = Mode.NORMAL;

    // Heading hold state
    private double targetHeading, prevHeading, headingRate;
    private long prevNanos;
    private double slewForward, slewStrafe, slewTurn;
    private double headingIntegral;
    private double lastShooterTargetRpm;
    private double batteryVoltage = 12.5;
    private long lastTrimMs;
    private long rampStartMs;
    private long rampIdleSinceMs;
    private double rampScale = 1;
    /** False once we have commanded speed but measured none: encoders absent or unplugged. */
    private boolean encoderFeedback = true;
    private long rpmZeroSinceMs;
    private boolean lockActive;
    private double lockX, lockY;

    // Mechanism state (only write when it changes)
    private double lastTurretPower = Double.NaN, lastShooterPower = Double.NaN, lastIntakePower = Double.NaN;
    private boolean shotLatched;
    private boolean wheelBeeped, turretBeeped, feedBlockLogged, lastShotHeld, lastFeedOn, lastLocked, staleLogged;
    private long wheelBandSinceMs;
    private double rpmIntegral;
    private long lastShooterNs;
    private android.media.ToneGenerator tone;
    private double shotLatchPower, shotLatchRpm, shotLatchTrim = Double.NaN;
    /** Feeder gate (shared implementation) and the debounce for counting one disc. */
    private final FeedGate gate = new FeedGate();
    private long feedOnSinceMs;
    private boolean ballCounted;
    /** True when the feeder has been commanded for a while but its encoder reports no motion. */
    private boolean intakeStalled;
    private long intakeStallSinceMs;
    /** Belt-slip detector: feeder running with no rpm dip = no disc actually arriving. */
    private long feedNoDiscSinceMs;
    private boolean noDiscLogged;
    /** Hubs put into MANUAL bulk-caching mode: cache is cleared once per loop. */
    private final java.util.List<com.qualcomm.hardware.lynx.LynxModule> hubs = new java.util.ArrayList<>();
    private double loopMs;
    /** Last table rpm that had a real range; the wheel idles at this after the tag is lost. */
    private double lastGoodRpm;
    private long lastRangeMs;
    /** Shot timing, so "it takes forever" becomes a number: press -> ready -> first disc -> gap. */
    private long shotPressMs, wheelReadyMs, lastFeedEdgeMs;
    private int burstBalls;
    private double burstGapMs;

    /** SHOOT_ONLY is a driver convenience, not a trap: drop back to NORMAL if idle this long. */
    public static double SHOOT_ONLY_TIMEOUT_S = 5.0;
    private long lastMechInputMs;

    // Last seen tag
    private boolean haveTag;
    private int tagId = -1;
    private double tx, ty, ta;
    /** Area of the biggest hive tag only, used for the shot distance. */
    private double hiveTa;
    private long lastAllianceSeenMs;
    private int lockedId = -1;
    private long lockedStampMs;

    // Per-hive-tag angle memory, so the midpoint does not jump when one tag leaves the frame.
    private final double[] hiveTxMem = {Double.NaN, Double.NaN};
    private long lastSeenMs;
    private long lastLogMs;

    @Override
    public void init() {
        HIVE_TAGS = ALLIANCE == Alliance.RED ? RED_HIVE_TAGS : BLUE_HIVE_TAGS;        // The two hives have different geometry in front of the lens, so each has its own K.
        if (ALLIANCE == Alliance.RED) ShooterCalc.DIST_K = ShooterCalc.DIST_K_RED;
        // blue keeps ShooterCalc.DIST_K as-is, so a Panels calibration is not overwritten
        fieldAim.reset();
        try {
            limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
            limelight.pipelineSwitch(PIPELINE);
            limelight.setPollRateHz(20);   // below the ~35 fps camera or getLatestResult() stalls
            limelight.start();
        } catch (Exception e) {
            limelight = null;
        }

        try {
            tone = new android.media.ToneGenerator(android.media.AudioManager.STREAM_MUSIC, 90);
        } catch (Exception e) {
            tone = null;            // no audio device on a Control Hub; the pad rumble is the signal
        }

        // Turret flags are static, so a test OpMode can leave them flipped. Reset every run.
        Turret.SERVO_IS_CONTINUOUS = true;
        Turret.MIRROR_B = false;
        Turret.INVERT = false;
        Turret.ONLY = 0;

        turret = Turret.find(hardwareMap);

        try {
            intake = hardwareMap.get(DcMotor.class, INTAKE_NAME);
            // NO ENCODER on this motor. RUN_USING_ENCODER with no encoder is how a REV motor ends
            // up "commanded but silent", which is exactly what the 2026-11-29 feeder did.
            intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            // BRAKE, so the feeder stops between discs instead of coasting a half-speed disc into
            // the flywheel during recovery. A dribbled disc is a short shot, not a missed beat.
            intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            if (intake instanceof DcMotorEx) {
                intakeEx = (DcMotorEx) intake;
                // Hardware alert: the REV hub flags this in its own telemetry as well.
                intakeEx.setCurrentAlert(INTAKE_CURRENT_LIMIT_A, CurrentUnit.AMPS);
            }
        } catch (Exception ignored) { }

        attachShooters();

        // ---- Bulk caching: one I2C transaction per loop instead of one per read ----
        // Every getVelocity()/getCurrent()/voltage read otherwise costs the hub its own round trip
        // at 50-100 Hz. MANUAL mode means clearBulkCache() must run exactly once per loop (below).
        try {
            for (com.qualcomm.hardware.lynx.LynxModule hub :
                    hardwareMap.getAll(com.qualcomm.hardware.lynx.LynxModule.class)) {
                hub.setBulkCachingMode(com.qualcomm.hardware.lynx.LynxModule.BulkCachingMode.MANUAL);
                hubs.add(hub);
            }
        } catch (Exception e) {
            hubs.clear();             // fall back to per-read transactions, still correct
        }

        // Start pose from the verified per-alliance field map (see FieldMap).
        double[] startPose = FieldMap.start(ALLIANCE == Alliance.BLUE);
        START_X = startPose[0];
        START_Y = startPose[1];
        START_HEADING_DEG = startPose[2];

        try {
            follower = Constants.createFollower(hardwareMap);
            follower.setStartingPose(new com.pedropathing.geometry.Pose(
                    START_X, START_Y, Math.toRadians(START_HEADING_DEG)));
        } catch (Exception e) {
            follower = null;
        }

        // Hardware report: one line that says what is actually missing, instead of guessing later.
        boolean poseOk = true;
        try {
            if (follower == null || follower.getPose() == null) poseOk = false;
        } catch (Exception e) {
            poseOk = false;
        }
        if (!poseOk) {
            // No odometry (Pinpoint I2C dead => LynxI2cDeviceSynch cbRead=0). Odometry-based aim
            // would steer on a garbage pose, so fall back to pure camera aim for this run.
            USE_FIELD_AIM = false;
            FF_ENABLED = false;
        }
        android.util.Log.i("HW_REPORT", String.format(
                "limelight=%s turret=%s shooter=%s/%s intake=%s pose=%s fieldAim=%s",
                limelight == null ? "MISSING" : "ok",
                turret == null ? "MISSING" : "ok",
                shooterA == null ? "MISSING" : shooterA.getDeviceName(),
                shooterB == null ? "MISSING" : shooterB.getDeviceName(),
                intake == null ? "MISSING" : intake.getDeviceName(),
                poseOk ? "ok" : "NO ODOMETRY (check Pinpoint I2C)",
                USE_FIELD_AIM ? "on" : "off"));


        telemetry.addData("limelight", limelight != null ? "ok" : "missing");
        telemetry.addData("turret", turret == null ? "missing" : turret.describe());
        telemetry.addData("drivetrain", follower != null ? "ok" : "missing");
        telemetry.update();
    }

    @Override
    public void start() {
        if (follower != null) follower.startTeleopDrive(true);
        prevNanos = System.nanoTime();
        if (follower != null) targetHeading = follower.getPose().getHeading();
        prevHeading = targetHeading;
        fieldAim.reset();
        // The robot is at a known pose and the turret is parked backwards, so the turret's world
        // bearing is known without a tag. Seed it: the turret can swing onto the hive immediately,
        // and the first tag sighting corrects the seed instead of establishing it.
        if (FIELD_AIM_SEED) fieldAim.seedAnchor(FieldMap.TURRET_HOME_DEG);
        android.util.Log.i("AIM_EVENT", String.format(
                "start pose %.0f,%.0f,%.0f seed=%.0f anchored=%s",
                START_X, START_Y, START_HEADING_DEG, FieldMap.TURRET_HOME_DEG, fieldAim.isAnchored()));
    }

    @Override
    public void loop() {
        long nowNano = System.nanoTime();
        double dt = Math.min((nowNano - prevNanos) / 1e9, 0.1);
        prevNanos = nowNano;
        if (!hubs.isEmpty()) {
            for (com.qualcomm.hardware.lynx.LynxModule hub : hubs) hub.clearBulkCache();
        }
        // Loop period, smoothed: a long loop is a late PID update, which reads as "the robot lags".
        loopMs = loopMs == 0 ? dt * 1000 : loopMs + 0.1 * (dt * 1000 - loopMs);

        if (follower != null) follower.update();

        // Shot in progress: the wheel is being driven by the right bumper.
        // Shooting is allowed from either pad: operator owns it, driver can also fire.
        boolean shotHeld = gamepad1.right_trigger > TRIGGER_DEADBAND
                || gamepad2.right_trigger > TRIGGER_DEADBAND;

        boolean mechInput = gamepad1.right_trigger > TRIGGER_DEADBAND
                || gamepad1.left_trigger > TRIGGER_DEADBAND
                || gamepad2.left_trigger > TRIGGER_DEADBAND
                || gamepad1.right_bumper || gamepad1.left_bumper
                || gamepad2.left_bumper
                || gamepad1.dpad_left || gamepad1.dpad_right;
        if (mechInput || lastShooterTargetRpm > 0) lastMechInputMs = System.currentTimeMillis();
        if (mode == Mode.SHOOT_ONLY && System.currentTimeMillis() - lastMechInputMs > SHOOT_ONLY_TIMEOUT_S * 1000) {
            mode = Mode.NORMAL;
        }

        // ---- Modes ----
        if (gamepad1.yWasPressed()) {
            mode = mode == Mode.MOVE_ONLY ? Mode.NORMAL : Mode.MOVE_ONLY;
        }
        if (gamepad1.xWasPressed()) {
            mode = mode == Mode.SHOOT_ONLY ? Mode.NORMAL : Mode.SHOOT_ONLY;
        }

        // ---- Live shot trim: dpad DOWN = too short = more power, dpad UP = too high = less ----
        long trimNow = System.currentTimeMillis();
        boolean upHeld = gamepad1.dpad_up;
        boolean downHeld = gamepad1.dpad_down;
        boolean upEdge = gamepad1.dpadUpWasPressed();
        boolean downEdge = gamepad1.dpadDownWasPressed();
        if (downEdge || (downHeld && trimNow - lastTrimMs > SHOT_TRIM_REPEAT_MS)) {
            shotPowerTrim += SHOT_POWER_TRIM_STEP;
            lastTrimMs = trimNow;
        } else if (upEdge || (upHeld && trimNow - lastTrimMs > SHOT_TRIM_REPEAT_MS)) {
            shotPowerTrim -= SHOT_POWER_TRIM_STEP;
            lastTrimMs = trimNow;
        }
        if (gamepad1.leftStickButtonWasPressed()) shotPowerTrim = 0;
        shotPowerTrim = clamp(shotPowerTrim, -SHOT_TRIM_MAX, SHOT_TRIM_MAX);
        if (gamepad1.backWasPressed()) AUTO_SHOOT = !AUTO_SHOOT;
        if (gamepad2.xWasPressed()) relocalize();
        if (gamepad2.yWasPressed()) logHiveBearing();
        if (gamepad1.leftStickButtonWasPressed()) {
            aim.reset();
            aim.zeroAngle();          // turret must be parked backwards when this is pressed
        }
        if (gamepad1.aWasPressed() && calPhase == 0 && turret != null) {
            calPhase = 1;
            calPhaseStartNs = System.nanoTime();
        }

        // ---- Speed paddles (drivetrain only) ----
        double speedScale = 1.0;    // always 100 %; RAMP_* shapes the launch

        boolean driveAllowed = mode != Mode.SHOOT_ONLY;
        boolean mechAllowed = mode != Mode.MOVE_ONLY;
        double heading = follower != null ? follower.getPose().getHeading() : 0;

        // ---- Drive ----
        updateExpRamp(driveAllowed);
        double driveScale = speedScale * rampScale;
        double forward = driveAllowed ? deadband(-gamepad2.left_stick_y) * driveScale : 0;
        double strafe = driveAllowed ? deadband(-gamepad2.left_stick_x) * driveScale : 0;
        double turnStick = driveAllowed ? deadband(-gamepad2.right_stick_x) * driveScale : 0;

        // No heading PID, no straight-line lock: the right stick IS the turn command.
        // (Was: heading hold + line lock, both removed 2026-11-21 - drivers want raw control.)
        double turnCmd = turnStick;
        double headingError = 0;          // kept for telemetry compatibility
        prevHeading = heading;
        double forwardCmd = forward, strafeCmd = strafe;

        // No limiter, no ramp: the stick is the command. DRIVE_SLEW_ENABLED brings the soft start
        // back if the belts start slipping again.
        // Stale link safety: Robocol can drop packets (seen in logcat). Holding the last stick
        // value would keep the robot driving with nobody touching anything, so zero it instead.
        boolean staleInput = false;
        if (STALE_INPUT_STOP && gamepad2.timestamp != 0) {
            // Gamepad.timestamp is not documented as nano or milli. Only call it stale when BOTH
            // readings agree it is old, so a unit mismatch cannot blank the drive.
            long asNano = (System.nanoTime() - gamepad2.timestamp) / 1000000L;
            long asMilli = System.currentTimeMillis() - gamepad2.timestamp;
            long ageMs = (asNano >= 0 && asNano < 60000) ? asNano
                    : (asMilli >= 0 && asMilli < 60000) ? asMilli : -1;
            if (ageMs > GAMEPAD_STALE_MS) {
                staleInput = true;
                forwardCmd = 0;
                strafeCmd = 0;
                turnCmd = 0;
                if (!staleLogged) {
                    staleLogged = true;
                    android.util.Log.w("DRIVE_EVENT", "STALE GAMEPAD " + ageMs + " ms - drive zeroed");
                }
            } else if (staleLogged && ageMs < 100) {
                staleLogged = false;
                android.util.Log.i("DRIVE_EVENT", "gamepad packets back (" + ageMs + " ms)");
            }
        }

        double cap = Math.min(1.0, MAX_DRIVE_POWER);
        if (DRIVE_SLEW_ENABLED) {
            slewForward = slewDir(slewForward, clamp(forwardCmd, -cap, cap), dt);
            slewStrafe = slewDir(slewStrafe, clamp(strafeCmd, -cap, cap), dt);
            slewTurn = slewDir(slewTurn, clamp(turnCmd, -cap, cap), dt);
        } else {
            slewForward = clamp(forwardCmd, -cap, cap);
            slewStrafe = clamp(strafeCmd, -cap, cap);
            slewTurn = clamp(turnCmd, -cap, cap);
        }

        if (follower != null) follower.setTeleOpDrive(slewForward, slewStrafe, slewTurn, true);

        // ---- Limelight ----
        updateTag();

        // On target = inside the wider hold band, so flywheel vibration cannot restart the hunt.
        boolean onTarget = haveTag && freshTag() && Math.abs(tx - AIM_OFFSET_DEG) <= SHOT_HOLD_DEG;

        readBattery();
        updateFeedForward();
        correctPose();

        double aimRange = ShooterCalc.distanceFromArea(hiveTa);

        // ---- Turret: manual override, then field aim, then vision ----
        double turretPower = 0;
        if (mechAllowed) {
            boolean freshAim = haveTag && freshTag();
            if (calPhase != 0) {
                turretPower = aim.manual(TURRET_CAL_DIR);
                long waitedMs = calPhaseStartNs == 0 ? 0 : (System.nanoTime() - calPhaseStartNs) / 1000000L;
                if (aim.atLimit()) {
                    calPhase = 0;                       // against the stop: nothing to measure
                    android.util.Log.i("TURRET_CAL", "aborted: at travel limit");
                } else if (calPhase == 1) {
                    // Wait for the slew to reach full calibrate power, then start the clock,
                    // so the ramp is not counted as turret motion.
                    double p = Math.abs(aim.lastPower());
                    if (p >= Math.abs(TURRET_MANUAL_POWER) * 0.98 && freshAim) {
                        calPhase = 2;
                        calPower = p;
                        calStartNs = System.nanoTime();
                        calTx0 = calTx1 = tx;
                    } else if (waitedMs > TURRET_CAL_WAIT_MS) {
                        // No tag to measure against: do not hold power on the servos forever.
                        calPhase = 0;
                        android.util.Log.i("TURRET_CAL", String.format(
                                "aborted: no tag in view after %d ms (tag=-1, tx=%.1f)", waitedMs, tx));
                    }
                } else {
                    if (freshAim) calTx1 = tx;
                    double sec = (System.nanoTime() - calStartNs) / 1e9;
                    if (sec >= TURRET_CAL_SECONDS) {
                        double deg = Math.abs(calTx1 - calTx0);
                        android.util.Log.i("TURRET_CAL", String.format(
                                "power=%.2f sec=%.2f deg=%.1f rate=%.0f deg/s tx0=%.1f tx1=%.1f",
                                calPower, sec, deg, deg / sec / calPower, calTx0, calTx1));
                        calPhase = 0;
                    }
                }
            } else if (gamepad1.dpad_left) {
                turretPower = aim.manual(-1);
            } else if (gamepad1.dpad_right) {
                turretPower = aim.manual(1);
            } else if (shotHeld && onTarget) {
                // Shooting and already pointed at the goal: hold still. The wheel shakes the
                // camera, and chasing that noise swings the turret off and back.
                aim.stop();
                turretPower = 0;
            } else if (USE_FIELD_AIM) {
                // Odometry points the turret; the camera only trims when it can see the goal.
                // No tag at all: swing to the configured hive point so the camera can lock without
                // the driver turning the whole robot.
                com.pedropathing.geometry.Pose pose = follower != null
                        ? follower.getPose() : new com.pedropathing.geometry.Pose();
                double p = freshAim
                        ? fieldAim.update(pose, tx - AIM_OFFSET_DEG, aimRange, true, tagId)
                        : fieldAim.updateToPoint(pose, hiveAimX(), hiveAimY());
                // tagId is negative when averaging tags, so hasTag() cannot match: gate on anchor.
                turretPower = fieldAim.isAnchored() && !aim.atLimit()
                        ? p
                        : aim.update(tx - AIM_OFFSET_DEG, freshAim);
            } else if (freshAim) {
                turretPower = aim.update(tx - AIM_OFFSET_DEG, true);
            } else {
                turretPower = 0;          // no search: hold still until a tag comes back
            }
            if (freshAim && FF_ENABLED && calPhase == 0 && !(shotHeld && onTarget)) {
                turretPower = clamp(turretPower + ffPower, -1, 1);
            }
            // Everything above must pass the +/-90 travel guard, or the dead-reckoned angle never
            // integrates (field aim drives the servo directly) and the limit never fires.
            if (calPhase == 0) turretPower = aim.applyGuard(turretPower);
        }
        setTurretPower(turretPower);

        // ---- Shooter: distance from the hive tags decides the speed ----
        double range = ShooterCalc.distanceFromArea(hiveTa);
        double tablePower = ShooterCalc.powerForDistance(range);
        double tableRpm = ShooterCalc.rpmForDistance(range);
        double ballisticRpm = ShooterCalc.rpmForDistanceBallistic(range);
        double wantedRpm = SHOOT_MODE == ShootMode.RANGE_TABLE ? tableRpm
                : SHOOT_MODE == ShootMode.RANGE_BALLISTIC ? ballisticRpm : Double.NaN;
        if (!Double.isNaN(wantedRpm)) wantedRpm = clamp(wantedRpm, 0, SHOOTER_MAX_RPM);
        boolean powerMode = SHOOT_MODE == ShootMode.RANGE_POWER;

        double trigger = Math.max(gamepad1.right_trigger, gamepad2.right_trigger);
        double shooterPower = 0;
        double targetRpm = 0;
        boolean rangeReady = range > 0 && (powerMode ? !Double.isNaN(tablePower) : !Double.isNaN(wantedRpm));

        boolean spinForward = false;
        if (mechAllowed) {
            // Remember the last real range so the wheel can stay warm through a tag gap.
            long rangeNowMs = System.currentTimeMillis();
            if (rangeReady && !Double.isNaN(wantedRpm)) {
                lastGoodRpm = wantedRpm;
                lastRangeMs = rangeNowMs;
            }
            boolean still = !AUTO_SHOOT_NEEDS_STILL
                    || (Math.abs(slewForward) < AUTO_SHOOT_STILL
                        && Math.abs(slewStrafe) < AUTO_SHOOT_STILL
                        && Math.abs(slewTurn) < AUTO_SHOOT_STILL);
            boolean spinMemory = AUTO_SHOOT && still && lastGoodRpm > 0
                    && rangeNowMs - lastRangeMs <= SPIN_MEMORY_MS
                    && (!AUTO_SHOOT_NEEDS_TURRET || turretOnHive());

            if (gamepad1.right_bumper || gamepad2.right_bumper) {
                // Right BUMPER reverses the flywheel (clear a jam).
                shooterPower = SHOOTER_REVERSE_POWER;
            } else if (trigger > TRIGGER_DEADBAND) {
                // Right TRIGGER shoots, at the table rpm for the measured range.
                spinForward = true;
            } else if (spinMemory) {
                // Hands-off: keep the wheel at the table rpm so a shot is instant. The turret is
                // NOT waited on (AUTO_SHOOT_NEEDS_TURRET=false): aim and spin run in parallel.
                spinForward = true;
            }

            if (spinForward) {
                boolean trimChanged = shotLatchTrim != shotPowerTrim;
                if (!shotHeld) {
                    // Idle spin follows the live range, or the last good range through the spin
                    // memory. Nothing is frozen here, so a new range is picked up immediately.
                    shotLatched = false;
                    if (!Double.isNaN(wantedRpm)) {
                        shotLatchRpm = clamp(wantedRpm + trimRpm(), 0, SHOOTER_MAX_RPM);
                        shotLatchPower = 0;
                    } else if (lastGoodRpm > 0) {
                        shotLatchRpm = clamp(lastGoodRpm + trimRpm(), 0, SHOOTER_MAX_RPM);
                        shotLatchPower = 0;
                    } else {
                        shotLatchRpm = 0;
                        shotLatchPower = powerMode ? clamp(SHOOT_FALLBACK_POWER + shotPowerTrim, 0, 1) : 0;
                    }
                } else if (!shotLatched || trimChanged
                        // pressed before a range existed: latched the fallback, must retry
                        || (shotLatchRpm <= 0 && !powerMode && rangeReady)) {
                    // Shot: latch ONCE so a second hive tag entering the frame cannot change the
                    // speed in the middle of a burst. Re-latch only when the trim actually moves.
                    if (powerMode) {
                        shotLatchRpm = 0;
                        shotLatchPower = Double.isNaN(tablePower)
                                ? SHOOT_FALLBACK_POWER
                                : clamp(tablePower + shotPowerTrim, 0, 1);
                    } else if (!Double.isNaN(wantedRpm)) {
                        shotLatchPower = 0;
                        shotLatchRpm = clamp(wantedRpm + trimRpm(), 0, SHOOTER_MAX_RPM);
                    } else if (lastGoodRpm > 0) {
                        // Tag lost mid-shot: the remembered range beats a blind fallback.
                        shotLatchPower = 0;
                        shotLatchRpm = clamp(lastGoodRpm + trimRpm(), 0, SHOOTER_MAX_RPM);
                    } else {
                        shotLatchPower = SHOOT_FALLBACK_POWER;
                        shotLatchRpm = 0;
                    }
                    shotLatchTrim = shotPowerTrim;
                    shotLatched = true;
                }
                shooterPower = shotLatchPower;
                targetRpm = shotLatchRpm;
            } else {
                shotLatched = false;
            }
        }
        lastShooterTargetRpm = targetRpm;
        updateEncoderHealth(targetRpm);
        setShooterSpeed(shooterPower, targetRpm);

        // ---- ready signals, same behaviour as Auto Shot Test ----
        boolean wheelOnSpeed = shotHeld && wheelSettled();
        boolean turretOnTarget = turretLocked();
        if (!shotHeld) wheelBeeped = false;
        if (wheelOnSpeed && !wheelBeeped) {
            wheelBeeped = true;
            beep(false);
            android.util.Log.i("SHOT_READY", String.format("WHEEL READY rpm=%.0f target=%.0f",
                    actualShooterRpm(), lastShooterTargetRpm));
        }
        if (!turretOnTarget) turretBeeped = false;
        if (turretOnTarget && !turretBeeped) {
            turretBeeped = true;
            beep(true);
        }

        // ---- Intake ----
        // Intake is deliberately available on BOTH pads: the driver can feed while moving.
        boolean intakeForward = gamepad1.left_trigger > TRIGGER_DEADBAND || gamepad2.left_trigger > TRIGGER_DEADBAND;
        boolean intakeReverse = gamepad1.left_bumper || gamepad2.left_bumper;
        // One-finger scoring: holding the shoot trigger also runs the feeder, gated exactly like a
        // manual feed (wheel on speed). Manual intake keeps working for loading discs.
        // The aim gate only applies to the automatic path, and only when a tag is actually visible:
        // with no tag the operator may be aiming by hand, which must still shoot.
        boolean aimOkForFeed = !haveTag || !AUTO_FEED_REQUIRES_AIM
                || Math.abs(tx - AIM_OFFSET_DEG) <= AUTO_FEED_AIM_DEG;
        boolean autoFeeding = AUTO_FEED && shotHeld && aimOkForFeed && !intakeForward && !intakeReverse;
        boolean feedCmd = intakeForward || autoFeeding;
        // The first disc of a burst waits for the settled band; the rest self-clock on the instant
        // band, so a 3-disc burst costs one recovery per disc instead of one recovery + 120 ms.
        boolean wheelGate = feedGate();
        // Feeding is refused only while a shot is actually being taken and the wheel is off speed.
        // Loading discs with the trigger must always work, so no shot in progress = always ready.
        boolean feedReady = !FEED_REQUIRES_READY || !shotHeld || wheelGate;
        double intakePower = 0;
        long feedNow = System.currentTimeMillis();
        if (mechAllowed) {
            if (intakeReverse) intakePower = INTAKE_REVERSE_POWER;
            else if (feedCmd && feedReady) {
                double scale = intakeForward
                        ? Math.max(gamepad1.left_trigger, gamepad2.left_trigger) : 1.0;
                intakePower = INTAKE_POWER * scale;
            }
        }
        // Shot timing, so "it takes forever" becomes one number per cycle in logcat.
        if (shotHeld && shotPressMs == 0) {
            shotPressMs = feedNow;
            wheelReadyMs = 0;
        }
        if (shotHeld && wheelReadyMs == 0 && lastShooterTargetRpm > 0 && wheelInBandNow()) {
            wheelReadyMs = feedNow;   // timestamp only; the settle beep above already fired
        }
        boolean feedingNow = intakePower > 0.01;
        if (feedingNow) {
            if (feedOnSinceMs == 0) feedOnSinceMs = feedNow;
            else if (!ballCounted && feedNow - feedOnSinceMs >= BALL_MIN_MS) {
                // Debounce: a one-loop blip is gate noise, not a disc.
                ballCounted = true;
                if (lastFeedEdgeMs != 0) burstGapMs = feedNow - lastFeedEdgeMs;
                lastFeedEdgeMs = feedNow;
                burstBalls++;
                android.util.Log.i("SHOT_TIMING", String.format(
                        "ball=%d press_to_ready=%d ms ready_to_ball=%d ms ball_gap=%.0f ms rpm=%.0f target=%.0f",
                        burstBalls,
                        (shotPressMs == 0 || wheelReadyMs == 0) ? -1 : (wheelReadyMs - shotPressMs),
                        wheelReadyMs == 0 ? -1 : (feedNow - wheelReadyMs),
                        burstGapMs, actualShooterRpm(), lastShooterTargetRpm));
            }
        } else {
            feedOnSinceMs = 0;
            ballCounted = false;
        }
        // Belt-slip detector. A disc passing the flywheel always steals speed, so a feeder that has
        // been running with no dip is not delivering: slipping belt, empty magazine, jam.
        if (feedingNow && lastShooterTargetRpm > 0) {
            double dip = actualShooterRpm() - lastShooterTargetRpm;
            if (dip < -FEED_DIP_RPM) {
                feedNoDiscSinceMs = 0;
                noDiscLogged = false;
            } else if (feedNoDiscSinceMs == 0) {
                feedNoDiscSinceMs = feedNow;
            } else if (!noDiscLogged && feedNow - feedNoDiscSinceMs > FEED_NO_DISC_MS) {
                noDiscLogged = true;
                android.util.Log.w("SHOT_EVENT", String.format(
                        "FEED NO-DISC: feeder on %.0f ms, no rpm dip (belt slip, empty, or jammed) "
                                + "rpm=%.0f target=%.0f", (double) (feedNow - feedNoDiscSinceMs),
                        actualShooterRpm(), lastShooterTargetRpm));
            }
        } else {
            feedNoDiscSinceMs = 0;
            noDiscLogged = false;
        }
        if (!shotHeld) {
            shotPressMs = 0;
            wheelReadyMs = 0;
            lastFeedEdgeMs = 0;
            burstBalls = 0;
            burstGapMs = 0;
            feedOnSinceMs = 0;
            ballCounted = false;
        }
        if (feedCmd && !intakeReverse && !feedReady && !feedBlockLogged) {
            feedBlockLogged = true;
            android.util.Log.i("SHOT_EVENT", String.format("FEED BLOCKED wheel=%.0f target=%.0f (needs +-%.0f)",
                    actualShooterRpm(), lastShooterTargetRpm, SHOT_READY_RPM));
        }
        if (!feedCmd) feedBlockLogged = false;

        // ---- Jam protection: too much current for too long cuts the motor entirely ----
        boolean overCurrent = false;
        long intakeNow = System.currentTimeMillis();
        if (intakeEx != null) {
            try {
                intakeCurrentA = intakeEx.getCurrent(CurrentUnit.AMPS);
                overCurrent = intakeEx.isOverCurrent() || intakeCurrentA > INTAKE_CURRENT_LIMIT_A;
            } catch (Exception ignored) { }
        }
        if (overCurrent) {
            if (intakeOverSinceMs == 0) intakeOverSinceMs = intakeNow;
            else if (!intakeTripped && intakeNow - intakeOverSinceMs > INTAKE_TRIP_HOLD_MS) {
                intakeTripped = true;
                intakeTripMs = intakeNow;
            }
        } else {
            intakeOverSinceMs = 0;
        }

        if (intakeTripped) {
            intakePower = 0;   // full stop, not a reduced power
            boolean released = !intakeForward && !intakeReverse;
            if (released && intakeNow - intakeTripMs > INTAKE_TRIP_COOLDOWN_MS) {
                intakeTripped = false;
                intakeOverSinceMs = 0;
            }
        }
        setIntakePower(intakePower);
        updateIntakeHealth(intakePower);

        // ---- Telemetry: shot + turret first, that is what the operator watches ----
        double wheelNow = actualShooterRpm();
        boolean wheelReady = wantedRpm > 0 && Math.abs(wheelNow - wantedRpm) <= SHOT_READY_RPM;
        telemetry.addLine("==== SHOT ====");
        telemetry.addData("table rpm  (want)", "%.0f", wantedRpm);
        telemetry.addData("wheel rpm   (now)", "%.0f%s", wheelNow, wheelReady ? "   READY" : "");
        telemetry.addData("shot trim (dpad)", "%+.0f rpm  ->  %.0f", shotPowerTrim * SHOOTER_RPM_AT_FULL_POWER, wantedRpm);
        telemetry.addData("shot ready", (wheelReady && turretLocked()) ? ">>> FIRE <<<"
                : (wheelReady ? "wheel ready, turret not locked" : "spinning up"));
        telemetry.addData("burst", String.format("%d discs, last gap %.0f ms, %s", burstBalls, burstGapMs,
                boostActive ? "BOOST" : (wheelInBandNow() ? "in band" : "recovering")));
        telemetry.addData("wheel ctrl", "ff %.2f | err %+.0f | I %+.2f | D %+.2f | cmd %.2f | rate %+.0f",
                ffLast, errLast, RPM_I_GAIN * rpmIntegral, -RPM_D_GAIN * rpmRate, cmdLast, rpmRate);
        telemetry.addData("feed gate", "%s  (band %.0f..%.0f, hyst %.0f)", gate.isOpen() ? "OPEN" : "closed",
                -SHOT_READY_RPM, SHOT_READY_OVER_RPM, FEED_GATE_HYST_RPM);
        telemetry.addData("auto shoot (pad1 back)", (AUTO_SHOOT ? "ON  " : "OFF ") + (turretLocked() ? "(turret locked)" : "(waiting for lock)"));
        telemetry.addLine("==== TURRET ====");
        telemetry.addData("turret", "%s   angle %.0f / +/-%.0f%s",
                turretLocked() ? "LOCKED" : (haveTag && freshTag() ? "TRACKING" : "NO TAG"),
                aim.angleDeg(), TurretAim.LIMIT_DEG, aim.atLimit() ? "  AT STOP" : "");
        telemetry.addData("tx / range", "%.1f deg / %.1f in", tx, range);
        telemetry.addData("mode / speed", mode + "   " + Math.round(speedScale * rampScale * 100) + "%");
        telemetry.addLine("---- DRIVE ----");
        telemetry.addData("throttle ramp", String.format("%.2f -> %.2f over %.0f s", rampScale, RAMP_END, RAMP_TIME_S));
        telemetry.addLine("---- MECH ----");
        telemetry.addData("tag id", haveTag ? (tagId < 0 ? "midpoint x" + (-tagId) : tagId) : -1);
        telemetry.addData("tx deg", tx);
        telemetry.addData("range in", range);
        telemetry.addData("hive ta", hiveTa);
        telemetry.addData("wanted power (table)", tablePower);
        telemetry.addData("shot trim (dpad)", String.format("%+.3f -> %.3f", shotPowerTrim, clamp(tablePower + shotPowerTrim, 0, 1)));
        telemetry.addData("shoot mode", SHOOT_MODE + (rangeReady ? "" : " (no range: calibrate DIST_K)"));
        telemetry.addData("flywheel mode", encoderFeedback ? "closed loop" : "OPEN LOOP (no encoder feedback)");
        telemetry.addData("battery V", String.format("%.1f  -> power x%.2f  (nominal %.1f V)",
                batteryVoltage, SHOOTER_VOLTAGE_COMP && batteryVoltage > SHOOTER_MIN_VOLTAGE
                        ? SHOOTER_NOMINAL_VOLTAGE / batteryVoltage : 1.0, SHOOTER_NOMINAL_VOLTAGE));
        telemetry.addData("shooter motors", shooterNames());
        telemetry.addData("DIST_K", ShooterCalc.DIST_K);
        telemetry.addData("shooter power", shooterPower);
        telemetry.addData("shot hold", shotHeld && onTarget ? "HOLDING STILL (on target)" : (shotHeld ? "aiming, off target" : "-"));
        telemetry.addData("turret power", turretPower);
        telemetry.addData("aim state", aim.isSearching() ? "SEARCHING" : "TRACKING");
        if (calPhase != 0) {
            telemetry.addData("TURRET CAL (pad2 X)", calPhase == 1 ? "ramping up..."
                    : String.format("timing %.2f / %.2f s", (System.nanoTime() - calStartNs) / 1e9, TURRET_CAL_SECONDS));
        }
        telemetry.addData("field aim", String.format("%s | %d tags mapped | turret %.0f | start %.0f,%.0f",
                fieldAim.isAnchored() ? "anchored" : "not anchored", TagMap.learnedCount(),
                fieldAim.deltaDeg(), START_X, START_Y));
        if (follower != null) {
            com.pedropathing.geometry.Pose gp = follower.getPose();
            double hb = FieldAim.bearingTo(gp, hiveAimX(), hiveAimY());
            double rel = Math.toDegrees(wrapPi(Math.toRadians(hb) - gp.getHeading()));
            telemetry.addData("hive", "%.0f,%.0f | bearing %.0f | %+.0f from nose%s",
                    hiveAimX(), hiveAimY(), hb, rel, FieldMap.hiveUnverified() ? "  (point UNVERIFIED)" : "");
            telemetry.addData("pose", "%.1f, %.1f  hdg %.0f  (pad2 X = relocalise)",
                    gp.getX(), gp.getY(), Math.toDegrees(gp.getHeading()));
        }
        telemetry.addData("odom ff", String.format("%.3f  (yaw %.0f deg/s)", ffPower, yawRateDeg));
        telemetry.addData("intake power", "%.2f / limit %.0f%%%s", intakePower, INTAKE_POWER * 100,
                (feedCmd && !intakeReverse && !feedReady)
                        ? String.format("   BLOCKED: wheel %.0f vs %.0f (needs +-%.0f, held %.0f ms)",
                            actualShooterRpm(), lastShooterTargetRpm, SHOT_READY_RPM, READY_HOLD_MS)
                        : "");
        telemetry.addData("feeder motor", "%.2f A   %s", intakeCurrentA,
                intakeStalled ? "DEAD - commanded but no current draw"
                        : (noDiscLogged ? "NO DISC - feeder running, wheel never dipped" : "ok"));
        telemetry.addData("intake current A", String.format("%.1f / %.1f limit%s", intakeCurrentA,
                INTAKE_CURRENT_LIMIT_A, intakeTripped ? "  TRIPPED - release to reset" : ""));
        telemetry.addData("drivetrain", follower == null ? "MISSING" : "ok");
        // isConnected() is a local timestamp check; getStatus() is a blocking HTTP GET.
        boolean llUp = limelight != null && limelight.isConnected();
        telemetry.addData("limelight", limelight == null ? "not in config"
                : llUp ? "ok, " + limelight.getTimeSinceLastUpdate() + " ms old"
                : "UNREACHABLE (no usb/net link)");
        telemetry.addData("sticks f/s/t", String.format("%.2f / %.2f / %.2f", forward, strafe, turnStick));
        telemetry.addData("ramped f/s/t", String.format("%.2f / %.2f / %.2f", slewForward, slewStrafe, slewTurn));
        telemetry.addData("ramp s / max power", RAMP_SECONDS + " / " + MAX_DRIVE_POWER);
        telemetry.addData("loop ms / hubs", String.format("%.1f ms / %d bulk", loopMs, hubs.size()));
        telemetry.update();

        long nowMs = System.currentTimeMillis();
        if (nowMs - lastLogMs > 1000) {
            lastLogMs = nowMs;
            fieldAim.logMap();
            android.util.Log.i("TELEOP_TELEM", String.format(
                    "mode=%s drive=%s follower=%s ff=%.3f yaw=%.0f V=%.1f rpm=%.0f/%.0f enc=%s speed=%.2f sticks=%.2f/%.2f/%.2f slew=%.2f/%.2f/%.2f tag=%d tx=%.1f range=%.1f shooter=%.2f ll=%s",
                    mode, driveAllowed, follower != null, ffPower, yawRateDeg, batteryVoltage, actualShooterRpm(), lastShooterTargetRpm, encoderFeedback, speedScale, forward, strafe, turnStick,
                    slewForward, slewStrafe, slewTurn, haveTag ? tagId : -1, tx, range, shooterPower,
                    limelight == null ? "noconfig" : (limelight.isConnected() ? "ok" : "unreachable")));

            // One line per second that answers "why did/didn't it shoot".
            android.util.Log.i("SHOT_PID", String.format(
                    "rpm=%.0f want=%.0f V=%.1f ff=%.3f err=%+.0f int=%.0f I=%+.2f D=%+.2f rate=%+.0f "
                            + "cmd=%.3f boost=%s gate=%s",
                    actualShooterRpm(), lastShooterTargetRpm, batteryVoltage, ffLast, errLast,
                    rpmIntegral, RPM_I_GAIN * rpmIntegral, -RPM_D_GAIN * rpmRate, rpmRate,
                    cmdLast, boostActive, gate.isOpen()));
            android.util.Log.i("SHOT_TELEM", String.format(
                    "want=%.0f now=%.0f ready=%s lock=%s tx=%.1f range=%.1f trig=%s bumper=%s auto=%s feed=%.2f feedOk=%s trip=%s V=%.1f rInteg=%.0f I=%.2f A",
                    wantedRpm, actualShooterRpm(), wheelSettled(), turretLocked(), tx, range,
                    shotHeld, gamepad1.right_bumper, AUTO_SHOOT, intakePower, feedReady, intakeTripped, batteryVoltage,
                    rpmIntegral, intakeCurrentA));

            // Edge events only: these are what a match log is actually read for.
            if (shotHeld != lastShotHeld) {
                lastShotHeld = shotHeld;
                android.util.Log.i("SHOT_EVENT", shotHeld
                        ? String.format("SHOT START want=%.0f now=%.0f lock=%s tx=%.1f range=%.1f auto=%s",
                            wantedRpm, actualShooterRpm(), turretLocked(), tx, range, AUTO_SHOOT)
                        : String.format("SHOT END   want=%.0f now=%.0f", wantedRpm, actualShooterRpm()));
            }
            boolean feedOn = intakePower > 0.01;
            if (feedOn != lastFeedOn) {
                lastFeedOn = feedOn;
                android.util.Log.i("SHOT_EVENT", String.format("FEED %s power=%.2f wheel=%.0f target=%.0f shot=%s",
                        feedOn ? "ON " : "OFF", intakePower, actualShooterRpm(), lastShooterTargetRpm, shotHeld));
            }
            if (intakeForward && !feedReady && !feedBlockLogged) {
                feedBlockLogged = true;
                android.util.Log.i("SHOT_EVENT", String.format("FEED BLOCKED shot=%s wheel=%.0f target=%.0f",
                        shotHeld, actualShooterRpm(), lastShooterTargetRpm));
            }
            boolean locked = turretLocked();
            if (locked != lastLocked) {
                lastLocked = locked;
                android.util.Log.i("SHOT_EVENT", String.format("TURRET %s tx=%.1f angle=%.0f",
                        locked ? "LOCKED" : "LOST  ", tx, aim.angleDeg()));
            }
        }
    }

    // ---- helpers ----

    /** M1, the right-hand paddle: Circle by default, or D-pad up when remapped. */
    private boolean paddleRightPressed() {
        return PADDLES_ARE_DEFAULT_M_BUTTONS ? gamepad2.bWasPressed() : gamepad2.dpadUpWasPressed();
    }

    /** M2, the left-hand paddle: Cross by default, or D-pad down when remapped. */
    private boolean paddleLeftPressed() {
        return PADDLES_ARE_DEFAULT_M_BUTTONS ? gamepad2.aWasPressed() : gamepad2.dpadDownWasPressed();
    }

    private void updateTag() {
        if (limelight == null) {
            haveTag = false;
            return;
        }
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            // No frame: drop the target so auto-shoot and aim cannot act on stale numbers.
            haveTag = false;
            hiveTa = 0;
            return;
        }
        lastFrameMs = System.currentTimeMillis();
        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (tags == null || tags.isEmpty()) {
            haveTag = false;
            hiveTa = 0;
            return;
        }
        LLResultTypes.FiducialResult best = null;
        LLResultTypes.FiducialResult locked = null;
        hiveTa = 0;
        long nowMs = System.currentTimeMillis();
        double sumTx = 0;
        double sumTa = 0;
        int n = 0;
        double anySum = 0;
        int anyN = 0;

        for (LLResultTypes.FiducialResult t : tags) {
            boolean inSet = false;
            for (int id : HIVE_TAGS) if (t.getFiducialId() == id) inSet = true;

            if (t.getFiducialId() == lockedId) locked = t;
            if (inSet) {
                hiveTa = Math.max(hiveTa, t.getTargetArea());
                sumTx += t.getTargetXDegrees();
                sumTa += t.getTargetArea();
                n++;
            }

            // Fallback pool: every tag on the field, used only when no alliance tag is visible.
            anySum += t.getTargetXDegrees();
            anyN++;
            if (best == null || t.getTargetArea() > best.getTargetArea()) best = t;
        }

        if (n > 0) {
            lastAllianceSeenMs = nowMs;
        } else if (LOCK_ANY_TAG && anyN > 0
                && nowMs - lastAllianceSeenMs > ANY_FALLBACK_MS) {
            // Alliance hive has been out of view for a while: lock whatever is there instead of
            // hunting. The delay is what stops it flipping between the red and blue hives.
            sumTx = anySum;
            sumTa = hiveTa * anyN;      // rough: every tag in frame
            n = anyN;
            for (LLResultTypes.FiducialResult t : tags) hiveTa = Math.max(hiveTa, t.getTargetArea());
        }

        if (AIM_AVERAGE_TAGS && n > 0) {
            tx = sumTx / n;                     // middle of everything visible in the set
            ty = 0;
            // Mean area, not max: the range should be to the MIDDLE of the hive, so aiming at the
            // midpoint and shooting at a nearer edge tag's distance would disagree.
            ta = sumTa / n;
            hiveTa = ta;
            tagId = -n;                         // negative = averaged over n tags
            lastSeenMs = nowMs;
            haveTag = true;
            return;
        }

        if (best == null) return;

        long nowLock = System.currentTimeMillis();
        LLResultTypes.FiducialResult chosen = best;
        if (locked != null && nowLock - lockedStampMs < LOCK_MS) {
            chosen = locked;
        } else {
            lockedId = best.getFiducialId();
        }
        if (chosen.getFiducialId() == lockedId) lockedStampMs = nowLock;

        tx = chosen.getTargetXDegrees();
        ty = chosen.getTargetYDegrees();
        ta = chosen.getTargetArea();
        tagId = chosen.getFiducialId();
        lastSeenMs = nowMs;
        haveTag = true;
    }

    private int hiveIndex(int id) {
        if (HIVE_TAGS == null) return -1;
        for (int i = 0; i < HIVE_TAGS.length && i < hiveTxMem.length; i++) {
            if (HIVE_TAGS[i] == id) return i;
        }
        return -1;
    }

    private boolean isHiveTag(int id) {
        if (HIVE_TAGS == null) return false;
        for (int t : HIVE_TAGS) if (t == id) return true;
        return false;
    }

    /**
     * Ready signal: one blip = wheel on speed, two blips = turret locked. The Control Hub has no
     * speaker, so the pad in the operator's hands is the reliable channel; a tone is attempted too.
     */
    private void beep(boolean turret) {
        if (!READY_BEEPS) return;
        try {
            if (turret) gamepad1.rumbleBlips(2);
            else gamepad1.rumble(140);
        } catch (Exception ignored) { }
        if (tone != null) {
            try {
                tone.startTone(turret ? android.media.ToneGenerator.TONE_PROP_BEEP2
                        : android.media.ToneGenerator.TONE_PROP_BEEP, 140);
            } catch (Exception ignored) { }
        }
    }

    /**
     * Slew one axis toward a target with different rates for speeding up and slowing down.
     * The up rate keeps the belts from seeing a step; the down rate makes release feel immediate.
     */
    private static double slewDir(double current, double target, double dt) {
        boolean speedingUp = Math.abs(target) > Math.abs(current)
                && Math.signum(target) == Math.signum(current);
        double rate = speedingUp ? DRIVE_RAMP_UP_PER_SEC : DRIVE_RAMP_DOWN_PER_SEC;
        return slew(current, target, rate * dt);
    }

    /**
     * Wheel settled: inside SHOT_READY_RPM of the target CONTINUOUSLY for READY_HOLD_MS.
     * The plain band test was enough to let the feeder open while the wheel was still sweeping
     * through the target on spin-up, which is why fresh-battery shots flew hot.
     */
    private boolean wheelSettled() {
        double target = lastShooterTargetRpm;
        if (target <= 0) { wheelBandSinceMs = 0; return false; }
        double err = actualShooterRpm() - target;
        boolean inBand = FEED_ONE_SIDED
                ? (err >= -SHOT_READY_RPM && err <= SHOT_READY_OVER_RPM)
                : Math.abs(err) <= SHOT_READY_RPM;
        if (!inBand) { wheelBandSinceMs = 0; return false; }
        if (wheelBandSinceMs == 0) wheelBandSinceMs = System.currentTimeMillis();
        return System.currentTimeMillis() - wheelBandSinceMs >= READY_HOLD_MS;
    }

    /** Instantaneous (no hold) version of the same band, for balls after the first in a burst. */
    private boolean wheelInBandNow() {
        double target = lastShooterTargetRpm;
        if (target <= 0) return false;
        double err = actualShooterRpm() - target;
        return FEED_ONE_SIDED
                ? (err >= -SHOT_READY_RPM && err <= SHOT_READY_OVER_RPM)
                : Math.abs(err) <= SHOT_READY_RPM;
    }

    /** Shared with Shot Bench, so a bench measurement is a match measurement. */
    private boolean feedGate() {
        return gate.update(actualShooterRpm(), lastShooterTargetRpm, rpmRate,
                System.currentTimeMillis());
    }

    /** True when the turret is pointed at the hive closely enough to shoot. */
    private boolean turretLocked() {
        return haveTag && freshTag() && !aim.atLimit()
                && Math.abs(tx - AIM_OFFSET_DEG) <= TURRET_READY_DEG;
    }

    /** Wider band used only to decide whether to keep the wheel spinning. */
    private boolean turretOnHive() {
        return haveTag && freshTag() && !aim.atLimit()
                && Math.abs(tx - AIM_OFFSET_DEG) <= AUTO_SHOOT_LOCK_DEG;
    }

    private boolean freshTag() {
        return haveTag && (System.currentTimeMillis() - lastSeenMs) < MAX_STALE_MS;
    }

    private void setTurretPower(double power) {
        if (turret == null || power == lastTurretPower) return;
        lastTurretPower = power;
        turret.setPower(power);
    }

    /**
     * Finds the two flywheel motors. Names on this robot have already changed twice
     * (turretShooter1/2 -> turretShootMotor1/2), so matching is by pattern, not by exact name:
     * any drive motor whose config name contains "shoot" is a candidate, lowest name first.
     */
    private void attachShooters() {
        java.util.TreeSet<String> candidates = new java.util.TreeSet<>();
        for (String name : hardwareMap.getAllNames(DcMotor.class)) {
            if (name.toLowerCase().contains("shoot")) candidates.add(name);
        }
        for (String name : LimelightAim.SHOOTER_NAMES) {
            try {
                if (hardwareMap.get(DcMotor.class, name) != null) candidates.add(name);
            } catch (Exception ignored) { }   // absent names throw; that is expected
        }

        for (String name : candidates) {
            DcMotor m;
            try {
                m = hardwareMap.get(DcMotor.class, name);
            } catch (Exception e) {
                continue;
            }
            if (m == null) continue;
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            if (m instanceof DcMotorEx) {
                ((DcMotorEx) m).setVelocityPIDFCoefficients(SHOOTER_KP, SHOOTER_KI, SHOOTER_KD, SHOOTER_KF);
            }
            if (shooterA == null) shooterA = m;
            else if (shooterB == null) { shooterB = m; break; }
        }
    }

    /** Names of the motors that were actually attached, for telemetry. */
    private String shooterNames() {
        return (shooterA == null ? "none" : shooterA.getDeviceName())
                + " / " + (shooterB == null ? "none" : shooterB.getDeviceName());
    }

    /**
     * If the wheel has been commanded for a second and still reads zero, the encoder is not
     * feeding back. Velocity control would then saturate, so fall back to open-loop power.
     */
    private void updateEncoderHealth(double targetRpm) {
        double measured = Math.abs(actualShooterRpm());
        if (targetRpm > 200 && measured < 30) {
            if (rpmZeroSinceMs == 0) rpmZeroSinceMs = System.currentTimeMillis();
            else if (System.currentTimeMillis() - rpmZeroSinceMs > 1000) encoderFeedback = false;
        } else {
            rpmZeroSinceMs = 0;
            if (measured > 100) encoderFeedback = true;
        }
    }

    /**
     * Scales a commanded power by nominal/actual pack voltage, so 0.60 delivers the same wheel
     * speed at 12.2 V as it did at 13.0 V. Clamped at 1.0.
     */
    private double scaleForBattery(double power) {
        if (!SHOOTER_VOLTAGE_COMP || power == 0) return power;
        if (batteryVoltage < SHOOTER_MIN_VOLTAGE) return power;   // sensor bad or pack dying
        double scale = SHOOTER_NOMINAL_VOLTAGE / batteryVoltage;
        return clamp(power * scale, -1, 1);
    }

    private void readBattery() {
        try {
            if (hardwareMap.voltageSensor != null && hardwareMap.voltageSensor.iterator().hasNext()) {
                batteryVoltage = hardwareMap.voltageSensor.iterator().next().getVoltage();
            }
        } catch (Exception ignored) { }
    }

    /**
     * The encoder lives on turretShootMotor2, which is the B motor, and B is driven with the
     * opposite sign, so its velocity reads negative. Prefer B, fall back to A, and use magnitude.
     */
    private double encoderMotorRpm() {
        if (shooterB instanceof DcMotorEx) {
            return Math.abs(((DcMotorEx) shooterB).getVelocity()) * 60.0 / SHOOTER_MOTOR_CPR;
        }
        if (shooterA instanceof DcMotorEx) {
            return Math.abs(((DcMotorEx) shooterA).getVelocity()) * 60.0 / SHOOTER_MOTOR_CPR;
        }
        return 0;
    }

    /** Raw motor-shaft RPM, before the flywheel gearing. Sanity-check the ratio with this. */
    private double actualShooterMotorRpm() {
        return encoderMotorRpm();
    }

    /**
     * Measured WHEEL speed in RPM, from the motor encoder and the gearing.
     * ticks/s -> motor rev/s (÷ CPR) -> wheel rev/s (× SHOOTER_WHEEL_PER_MOTOR) -> RPM.
     */
    private double actualShooterRpm() {
        return encoderMotorRpm() * SHOOTER_WHEEL_PER_MOTOR;
    }

    /**
     * Pulls the odometry pose toward what the mapped tag range says. Range only: with no turret
     * encoder we cannot make a bearing fix without corrupting the heading. Small, rate-limited,
     * and off by default until the turret rate is calibrated.
     */
    private void correctPose() {
        if (!POSE_CORRECTION || follower == null || !haveTag || !freshTag()) return;
        if (tagId <= 0) return;
        double[] t = TagMap.get(tagId);
        double range = ShooterCalc.distanceFromArea(hiveTa);
        if (t == null || range <= 0) return;

        com.pedropathing.geometry.Pose p = follower.getPose();
        double dx = t[0] - p.getX(), dy = t[1] - p.getY();
        double predicted = Math.hypot(dx, dy);
        double err = range - predicted;
        if (Math.abs(err) < POSE_CORRECTION_MIN_ERR_IN) return;

        double step = Math.max(-POSE_CORRECTION_MAX_IN, Math.min(POSE_CORRECTION_MAX_IN,
                err * POSE_CORRECTION_GAIN));
        follower.setPose(new com.pedropathing.geometry.Pose(
                p.getX() + step * dx / predicted,
                p.getY() + step * dy / predicted,
                p.getHeading()));
    }

    /**
     * Feed-forward from odometry. A yaw of +dpsi makes the target appear dpsi further right, so
     * the turret must rotate the same amount the other way to hold the aim point in the field.
     * Sideways travel does the same at a rate of v_right / range.
     */
    /**
     * Exponential throttle: while the driver holds a stick, the allowed power grows from
     * RAMP_START to RAMP_END over RAMP_TIME_S, following RAMP_START * (RAMP_END/RAMP_START)^(t/T).
     * That is a true exponential (equal ratios per second) and it lands exactly on RAMP_END at
     * RAMP_TIME_S. Releasing the sticks for RAMP_RESET_MS starts it over.
     */
    private void updateExpRamp(boolean driveAllowed) {
        long now = System.currentTimeMillis();
        boolean moving = driveAllowed && (Math.abs(gamepad2.left_stick_y) > 0.06
                || Math.abs(gamepad2.left_stick_x) > 0.06
                || Math.abs(gamepad2.right_stick_x) > 0.06);

        if (!EXP_RAMP_ENABLED) {
            rampScale = 1;
            return;
        }
        if (!moving) {
            if (rampIdleSinceMs == 0) rampIdleSinceMs = now;
            if (now - rampIdleSinceMs > RAMP_RESET_MS) {
                rampStartMs = 0;
                rampScale = RAMP_START;
            }
            return;
        }
        rampIdleSinceMs = 0;
        if (rampStartMs == 0) {
            rampStartMs = now;
            rampScale = RAMP_START;
            return;
        }

        double t = (now - rampStartMs) / 1000.0;
        double ratio = Math.pow(RAMP_END / RAMP_START, Math.min(t, RAMP_TIME_S) / RAMP_TIME_S);
        rampScale = Math.min(RAMP_END, RAMP_START * ratio);
    }

    private void updateFeedForward() {
        ffPower = 0;
        if (follower == null) {
            return;
        }

        long now = System.nanoTime();
        double dt = prevPoseNs == 0 ? 0 : (now - prevPoseNs) / 1e9;
        prevPoseNs = now;

        double heading = follower.getPose().getHeading();
        double x = follower.getPose().getX();
        double y = follower.getPose().getY();

        if (dt <= 0 || dt > 0.5) {
            prevHeadingRad = heading;
            prevX = x;
            prevY = y;
            return;
        }

        yawRateDeg = Math.toDegrees(wrapPi(heading - prevHeadingRad)) / dt;

        double vxField = (x - prevX) / dt;
        double vyField = (y - prevY) / dt;
        double vRight = -vxField * Math.sin(heading) + vyField * Math.cos(heading);
        double range = ShooterCalc.distanceFromArea(hiveTa);
        double latRateDeg = range > 5 ? Math.toDegrees(vRight / range) : 0;

        prevHeadingRad = heading;
        prevX = x;
        prevY = y;

        if (!FF_ENABLED || TURRET_RATE_DEG_PER_SEC <= 1) {
            return;
        }
        double wantRate = yawRateDeg + latRateDeg;
        ffPower = clamp(FF_SIGN * wantRate / TURRET_RATE_DEG_PER_SEC, -FF_MAX_POWER, FF_MAX_POWER);
    }

    /**
     * Power added per rpm of error, on top of the feed-forward.
     * 0.0008 was measured wrong on 2026-11-29 with the four weight wheel: at the 250 rpm boost
     * handover it commanded ~0.98 power, the flywheel kept accelerating and overshot to 3114 rpm
     * (+435 over a 2679 target) for the first second. A heavy wheel needs a small P; the integrator
     * is what actually holds the speed.
     */
    public static double RPM_P_GAIN = 0.0005;
    /** Power per rpm-second of accumulated error. Removes the standing error P alone cannot. */
    public static double RPM_I_GAIN = 0.0015;
    /**
     * Power per rpm/s of ACCELERATION, subtracted. Without it a heavy wheel cannot stop on target:
     * the 2026-11-29 bench showed 2486 -> 3171 rpm (+492) because ff + P + I was still saturating
     * 1.0 while the wheel climbed. D cuts power BEFORE the target instead of after it.
     */
    public static double RPM_D_GAIN = 0.00004;
    /**
     * Don't fire while the wheel is still climbing faster than this (rpm/s).
     * 600 was measured too loose on 2026-11-29: the gate opened at 2629 rpm with the wheel rising
     * 547 rpm/s and it went on to 2886, so the first disc of a cold burst left hot.
     */
    public static double FEED_MAX_RISE_RPM_S = 250;
    /** Integrator clamp, rpm-seconds. Big enough to cover a 15 % pack error, small enough to unwind. */
    public static double RPM_INTEGRAL_MAX = 1500;
    /** Kept for compatibility with older OpModes; the new law has no boost/brake phases. */
    /** Sentinel key meaning "last thing sent was the boost". */

    /**
     * Wheel control.
     *
     * ONE continuous power law, not a boost->velocity handover. The handover was a seam: full power
     * below (target - SPINUP_BOOST_RPM), then setVelocity() above it, so the loop bounced between
     * "slam power" and "cancel that, use the PID" right at the boundary and the wheel froze at
     * ~1600 rpm forever (logged 2026-11-21). This has no seam:
     *
     *   power = feed-forward(rpm / full-power rpm) + RPM_P_GAIN * (rpm - measured)
     *
     * The feed-forward gets close from a standstill, the P term drives both up AND down (a negative
     * error produces less than feed-forward, so the wheel coasts off), and nothing switches modes.
     */
    private void setShooterSpeed(double power, double rpm) {
        long nowNs = System.nanoTime();
        double dtSeconds = lastShooterNs == 0 ? 0.02 : Math.min((nowNs - lastShooterNs) / 1e9, 0.1);
        lastShooterNs = nowNs;
        if (rpm <= 0) rpmIntegral = 0;
        if (rpm > 0 && !encoderFeedback) {
            // No encoder: power for the requested speed, clamped. Without this the P law sees
            // measured=0 forever and slams full power.
            closedLoopRpm = false;
            applyWheelPower(clamp(rpm / SHOOTER_RPM_AT_FULL_POWER, 0, 1));
            return;
        }
        if (rpm > 0) {
            double measured = Math.abs(actualShooterRpm());
            // Filtered acceleration, needed by the boost exit, the D term and the feed gate.
            double rawRate = lastMeasuredNs == 0 ? 0 : (measured - lastMeasuredRpm) / dtSeconds;
            // Heavier filter (0.9): the 28 CPR encoder gives ~+-950 rpm/s of quantisation noise at
            // 20 ms, and a fast D term chases it into a +-100 rpm ring.
            rpmRate = rpmRate * 0.9 + Math.min(Math.max(rawRate, -4000), 4000) * 0.1;
            lastMeasuredRpm = measured;
            lastMeasuredNs = nowNs;
            double ff = clamp(rpm / SHOOTER_RPM_AT_FULL_POWER, 0, 1);
            double err = rpm - measured;
            // Spin-up boost. A power law has no overshoot to fear: at the target the command equals
            // the flywheel's own equilibrium, so full power until it is close is free time (from
            // cold that is most of the 1.2-1.5 s). The integrator is frozen here so the boost
            // cannot wind it up and leave a hot shot behind.
            // Boost exit is on PROJECTED speed, not current speed: with four weights the wheel
            // carries ~400 rpm past the target if power is only cut when it arrives there.
            if (SPINUP_BOOST && err > SPINUP_BOOST_RPM
                    && measured + rpmRate * BOOST_LEAD_S < rpm) {
                boostActive = true;
                ffLast = ff;
                errLast = err;
                cmdLast = 1.0;
                closedLoopRpm = true;
                applyWheelPower(1.0);
                lastShooterPower = 10000 + Math.round(rpm / 10.0) * 10;   // for telemetry only
                return;
            }
            boostActive = false;
            // PI on the encoder. P alone leaves a standing error equal to the feed-forward error
            // divided by the gain - on a sagging pack that was ~220 rpm too fast (logged
            // 2026-11-21: "still shoots way too hot"). The integrator is what makes the wheel
            // battery-independent: it walks the command to whatever power actually produces rpm.
            rpmIntegral = clamp(rpmIntegral + err * dtSeconds, -RPM_INTEGRAL_MAX, RPM_INTEGRAL_MAX);
            double cmd = clamp(ff + RPM_P_GAIN * err + RPM_I_GAIN * rpmIntegral
                    - RPM_D_GAIN * rpmRate, 0, 1);
            ffLast = ff;
            errLast = err;
            cmdLast = cmd;
            closedLoopRpm = true;
            applyWheelPower(cmd);
            lastShooterPower = 10000 + Math.round(rpm / 10.0) * 10;   // for telemetry only
            return;
        }
        closedLoopRpm = false;
        applyWheelPower(power);
        lastShooterPower = power;
    }

    /** Power to both flywheel motors with the invert flags and battery compensation applied. */
    /** Set while commanding an rpm target, so applyWheelPower skips the voltage scale. */
    private boolean closedLoopRpm;
    /** True while the spin-up boost is commanding full power. */
    private boolean boostActive;
    /** Filtered wheel acceleration, rpm/s, for the D term and the "still climbing" feed gate. */
    private double rpmRate, lastMeasuredRpm;
    private long lastMeasuredNs;
    /** Last PID terms, so telemetry can show why the wheel is doing what it does. */
    private double ffLast, errLast, cmdLast;

    private void applyWheelPower(double power) {
        // Only open-loop power is voltage-scaled. With rpm control the loop already corrects for
        // battery, and scaling it too was doubling the factor (why RPM_P_GAIN kept needing halving).
        double scaled = power > 0.001 ? (closedLoopRpm ? power : scaleForBattery(power)) : power;
        double p = LimelightAim.SHOOTER_INVERT ? -scaled : scaled;
        if (shooterA != null) {
            if (Math.abs(scaled) < 1e-4 && shooterA instanceof DcMotorEx) {
                ((DcMotorEx) shooterA).setVelocity(0);   // BRAKE holds the wheel, FLOAT coasts
            } else {
                shooterA.setPower(p);
            }
        }
        if (shooterB != null) shooterB.setPower(LimelightAim.SHOOTER_B_REVERSED ? -p : p);
    }

    private void setIntakePower(double power) {
        if (intake == null || power == lastIntakePower) return;
        lastIntakePower = power;
        intake.setPower(power);
    }

    /**
     * The feeder has no encoder, so current is the only honest "is it doing anything" signal.
     * A commanded motor drawing nothing is unplugged / on a dead port; one drawing a lot is jammed
     * (the jam path below handles that separately).
     */
    private void updateIntakeHealth(double cmd) {
        long now = System.currentTimeMillis();
        if (Math.abs(cmd) < 0.5 || intakeEx == null) {
            intakeStallSinceMs = 0;
            intakeStalled = false;
            return;
        }
        boolean drawing = intakeCurrentA > INTAKE_IDLE_CURRENT_A;
        if (!drawing) {
            if (intakeStallSinceMs == 0) intakeStallSinceMs = now;
            else if (!intakeStalled && now - intakeStallSinceMs > INTAKE_DEAD_MS) {
                intakeStalled = true;
                android.util.Log.w("SHOT_EVENT", String.format(
                        "INTAKE DEAD: commanded %.2f but only %.2f A drawn "
                                + "(plug / port / no hub power - current is readable without an encoder)",
                        cmd, intakeCurrentA));
            }
        } else {
            intakeStallSinceMs = 0;
            intakeStalled = false;
        }
    }

    /** The stronger of two analog axes, so either gamepad can drive without fighting the other. */
    private static double pick(double a, double b) {
        return Math.abs(a) >= Math.abs(b) ? a : b;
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

    // ---- field geometry ----

    /** Hive aim point for this alliance, from FieldMap. */
    private double hiveAimX() {
        return FieldMap.hiveX(ALLIANCE == Alliance.BLUE);
    }

    private double hiveAimY() {
        return FieldMap.hiveY(ALLIANCE == Alliance.BLUE);
    }

    /**
     * RELOCALISE (pad 2 X): tell the robot "I am at the parking-zone start pose". Resets odometry,
     * the turret's dead-reckoned angle and the field-aim anchor together, so all three agree again.
     * Press it with the robot physically at the start pose and the turret parked backwards.
     */
    private void relocalize() {
        if (follower != null) {
            follower.setPose(new com.pedropathing.geometry.Pose(
                    START_X, START_Y, Math.toRadians(START_HEADING_DEG)));
        }
        aim.reset();
        aim.zeroAngle();
        fieldAim.reset();
        if (FIELD_AIM_SEED) fieldAim.seedAnchor(FieldMap.TURRET_HOME_DEG);
        android.util.Log.i("AIM_EVENT", String.format(
                "RELOCALISED pose=%.0f,%.0f,%.0f seed=%.0f", START_X, START_Y, START_HEADING_DEG,
                FieldMap.TURRET_HOME_DEG));
    }

    /** LEARN HIVE (pad 2 Y): log the bearing this pose needs, so the hive point can be baked. */
    private void logHiveBearing() {
        if (follower == null) return;
        com.pedropathing.geometry.Pose p = follower.getPose();
        double bearing = FieldAim.bearingTo(p, hiveAimX(), hiveAimY());
        double rel = wrapPi(Math.toRadians(bearing) - p.getHeading());
        android.util.Log.i("AIM_EVENT", String.format(
                "HIVE pose=%.1f,%.1f,%.0f point=%.0f,%.0f bearing=%.1f rel_to_nose=%.1f "
                        + "range=%.1f tx=%.1f turret=%.0f",
                p.getX(), p.getY(), Math.toDegrees(p.getHeading()), hiveAimX(), hiveAimY(),
                bearing, Math.toDegrees(rel),
                Math.hypot(hiveAimX() - p.getX(), hiveAimY() - p.getY()), tx, aim.angleDeg()));
    }

    /** Dpad trim is stored in power units; everything downstream wants rpm. */
    private double trimRpm() {
        return shotPowerTrim * SHOOTER_RPM_AT_FULL_POWER;
    }

    private static double wrapPi(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a <= -Math.PI) a += 2 * Math.PI;
        return a;
    }

    @Override
    public void stop() {
        if (follower != null) follower.breakFollowing();
        if (limelight != null) limelight.stop();
        if (turret != null) turret.stop();
        setShooterSpeed(0, 0);
        setIntakePower(0);
    }
}
