package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

/**
 * UNHINGED. Everything manual, nothing limiting.
 *
 *   NO power cap, NO ramp, NO heading hold, NO line lock, NO turret travel guard, NO auto aim,
 *   NO feed gating, NO odometry. Stick = power, straight through. Small stick = small motion.
 *
 * Drive (either pad, whichever is deflected further):
 *   left stick ............ forward / strafe          right stick X ....... turn
 *   (strafe is real: left stick X drives the drives' lateral component directly)
 *
 * Shooter (either pad):
 *   right trigger ......... spin the wheel at WHEEL_POWER (dpad up/down changes it live)
 *   right bumper .......... wheel reverse
 *   left trigger .......... intake                  left bumper ......... intake reverse
 *   dpad left / right ..... turret jog at TURRET_POWER (raw servo power, no limits)
 *
 * Both pads can drive and shoot at the same time; inputs are maxed, never gated.
 */
@Disabled
@TeleOp(name = "Unhinged", group = "1 Match")
public class UnhingedTeleOp extends OpMode {

    // ---- drive ----
    public static double STICK_DEADBAND = 0.04;   // tiny: proportional, no ramp
    public static double DRIVE_POWER = 1.0;        // no cap

    // ---- shooter ----
    public static double WHEEL_POWER = 0.90;       // dpad up/down adjusts
    public static double WHEEL_STEP = 0.05;
    public static double REVERSE_POWER = -0.60;

    // ---- intake ----
    public static double INTAKE_POWER = 1.0;
    public static double INTAKE_REVERSE_POWER = -1.0;

    // ---- turret: raw power, no guard ----
    public static double TURRET_POWER = 0.35;

    private DcMotor fl, fr, bl, br, shooterA, shooterB, intake;
    private Turret turret;

    // Corner mapping verified with Motor Direction Test: config names do NOT match the corners.
    private static final double FL_SIGN = -1, FR_SIGN = 1, BL_SIGN = 1, BR_SIGN = 1;

    @Override
    public void init() {
        fl = motor("front_left_motor");
        bl = motor("front_right_motor");
        fr = motor("back_left_motor");
        br = motor("back_right_motor");

        java.util.TreeSet<String> shooters = new java.util.TreeSet<>();
        for (String n : hardwareMap.getAllNames(DcMotor.class)) {
            String l = n.toLowerCase();
            if (l.contains("shoot")) shooters.add(n);
            else if (l.contains("intake")) intake = motor(n);
        }
        for (String n : shooters) {
            DcMotor m = motor(n);
            if (m == null) continue;
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            if (shooterA == null) shooterA = m; else if (shooterB == null) { shooterB = m; break; }
        }

        Turret.SERVO_IS_CONTINUOUS = true;
        Turret.MIRROR_B = false;
        Turret.INVERT = false;
        Turret.ONLY = 0;
        turret = Turret.find(hardwareMap);

        telemetry.addData("drive", String.format("FL=%s FR=%s BL=%s BR=%s",
                name(fl), name(fr), name(bl), name(br)));
        telemetry.addData("shooter", (name(shooterA)) + " / " + name(shooterB));
        telemetry.addData("intake", name(intake));
        telemetry.addData("turret", turret == null ? "missing" : turret.describe());
        telemetry.update();
    }

    @Override
    public void loop() {
        // ---- drive: raw, proportional, both pads maxed ----
        double f = Math.abs(-gamepad1.left_stick_y) > Math.abs(-gamepad2.left_stick_y)
                ? -gamepad1.left_stick_y : -gamepad2.left_stick_y;
        double s = Math.abs(-gamepad1.left_stick_x) > Math.abs(-gamepad2.left_stick_x)
                ? -gamepad1.left_stick_x : -gamepad2.left_stick_x;
        double t = Math.abs(-gamepad1.right_stick_x) > Math.abs(-gamepad2.right_stick_x)
                ? -gamepad1.right_stick_x : -gamepad2.right_stick_x;

        f = dead(f) * DRIVE_POWER;
        s = dead(s) * DRIVE_POWER;
        t = dead(t) * DRIVE_POWER;

        // robot-centric mecanum; strafe positive = right
        set(fl, FL_SIGN * (f - s - t));
        set(fr, FR_SIGN * (f + s + t));
        set(bl, BL_SIGN * (f + s - t));
        set(br, BR_SIGN * (f - s + t));

        // ---- shooter power, adjustable live ----
        if (gamepad1.dpad_up || gamepad2.dpad_up) WHEEL_POWER = clamp(WHEEL_POWER + WHEEL_STEP, 0, 1);
        if (gamepad1.dpad_down || gamepad2.dpad_down) WHEEL_POWER = clamp(WHEEL_POWER - WHEEL_STEP, 0, 1);

        boolean wheelRev = gamepad1.right_bumper || gamepad2.right_bumper;
        boolean wheelFwd = gamepad1.right_trigger > 0.05 || gamepad2.right_trigger > 0.05;
        double wheel = wheelRev ? REVERSE_POWER : (wheelFwd ? WHEEL_POWER : 0);
        double wp = LimelightAim.SHOOTER_INVERT ? -wheel : wheel;
        if (shooterA != null) shooterA.setPower(wp);
        if (shooterB != null) shooterB.setPower(LimelightAim.SHOOTER_B_REVERSED ? -wp : wp);

        // ---- intake: both pads, no gating ----
        double feed = 0;
        if (gamepad1.left_bumper || gamepad2.left_bumper) feed = INTAKE_REVERSE_POWER;
        else if (gamepad1.left_trigger > 0.05 || gamepad2.left_trigger > 0.05) feed = INTAKE_POWER;
        if (intake != null) intake.setPower(feed);

        // ---- turret: raw power, no travel guard, no auto aim ----
        double tp = 0;
        if (gamepad1.dpad_left || gamepad2.dpad_left) tp = -TURRET_POWER;
        else if (gamepad1.dpad_right || gamepad2.dpad_right) tp = TURRET_POWER;
        if (turret != null) turret.setPower(tp);

        telemetry.addData("drive f/s/t", "%.2f / %.2f / %.2f", f, s, t);
        telemetry.addData("wheel power", "%.2f%s", WHEEL_POWER, wheelFwd ? "  FIRING" : "");
        telemetry.addData("turret power", "%.2f", tp);
        telemetry.addData("intake", "%.2f", feed);
        telemetry.addLine("UNHINGED: no cap, no ramp, no locks. dpad U/D = wheel power");
        telemetry.update();
    }

    @Override
    public void stop() {
        set(fl, 0); set(fr, 0); set(bl, 0); set(br, 0);
        if (shooterA != null) shooterA.setPower(0);
        if (shooterB != null) shooterB.setPower(0);
        if (intake != null) intake.setPower(0);
        if (turret != null) turret.stop();
    }

    // ---- helpers ----
    private DcMotor motor(String name) {
        try {
            DcMotor m = hardwareMap.get(DcMotor.class, name);
            if (m != null) m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            return m;
        } catch (Exception e) { return null; }
    }

    private static void set(DcMotor m, double p) {
        if (m != null) m.setPower(clamp(p, -1, 1));
    }

    private static String name(DcMotor m) { return m == null ? "missing" : m.getDeviceName(); }

    private double dead(double v) { return Math.abs(v) < STICK_DEADBAND ? 0 : v; }

    private static double clamp(double v, double lo, double hi) { return Math.max(lo, Math.min(hi, v)); }
}
