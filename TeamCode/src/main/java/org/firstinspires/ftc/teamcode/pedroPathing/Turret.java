package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * The two-servo turret.
 *
 * The robot has two Axon servos driving the same turret, on ports 4 and 5. They can be
 * configured in the Driver Station either as plain Servos (position control) or as
 * Continuous Rotation Servos (power control), and the config files on the hub use three
 * different name sets, so this class finds whichever pair is present and remembers the mode.
 *
 * Position mode: setAngleDeg() maps degrees through SERVO_CENTER / SERVO_DEG_PER_UNIT.
 * Continuous mode: setPower() drives both, with B mirrored if the servos face each other.
 */
public final class Turret {

    /** Candidate names, in the order the hub's config files use them. First two found win. */
    public static String[] NAMES = {
            "turret_servo_a", "turret_servo_b",
            "turretServoLeft", "turretServoRight",
            "servoLeft", "servoRight",
            "turret", "turret2",
    };

    /** Set true if the two servos are mounted facing each other and need opposite commands. */
    public static boolean MIRROR_B = false;

    /** Flip if a positive angle turns the turret the wrong way. */
    public static boolean INVERT = false;

    /**
     * Max commanded travel, degrees per second. Low = gentle on the servo rail.
     * Two Axon MAX MK2 on one hub brown out on big jumps, which shows up as lag/reboot.
     */
    public static double SLEW_DEG_PER_SEC = 60;

    /** Only write a servo when its value moved this much, to keep the bus quiet. */
    public static double WRITE_EPSILON = 0.001;

    /** Which servo to drive: 0 = both, 1 = A only, 2 = B only. Isolates a lagging servo. */
    public static int ONLY = 0;

    /**
     * True when the servos are configured as Servos in the Driver Station but are programmed
     * as CONTINUOUS rotation. Then 0.5 is stop, and everything either side is speed - a
     * position command like 0.0 spins them forever.
     */
    public static boolean SERVO_IS_CONTINUOUS = true;

    // Position mode mapping: servo value = CENTER + deg / DEG_PER_UNIT
    public static double SERVO_CENTER = 0.5;
    public static double SERVO_DEG_PER_UNIT = 180;

    private Servo a, b;
    private CRServo ca, cb;
    private String nameA, nameB;

    // Slew state for position mode.
    private double targetDeg, cmdDeg;
    private long slewNano;
    private boolean slewInit;
    private double lastPosA = Double.NaN, lastPosB = Double.NaN;

    private Turret() {}

    /** Finds the turret servos in the active robot config. Returns null when none are configured. */
    public static Turret find(HardwareMap hardwareMap) {
        Turret t = new Turret();
        for (String name : NAMES) {
            if (t.nameA == null) {
                if (t.tryAttach(hardwareMap, name)) t.nameA = name;
            } else if (t.nameB == null && t.tryAttach(hardwareMap, name)) {
                t.nameB = name;
            }
        }
        if (t.nameA == null) return null;
        return t;
    }

    private boolean tryAttach(HardwareMap hardwareMap, String name) {
        try {
            CRServo cr = hardwareMap.get(CRServo.class, name);
            if (cr != null) {
                if (ca == null) ca = cr; else cb = cr;
                return true;
            }
        } catch (Exception ignored) { }
        try {
            Servo s = hardwareMap.get(Servo.class, name);
            if (s != null) {
                if (s instanceof PwmControl) {
                    try {
                        ((PwmControl) s).setPwmRange(new PwmControl.PwmRange(500, 2500));
                    } catch (Exception ignored) { }
                }
                if (a == null) a = s; else b = s;
                return true;
            }
        } catch (Exception ignored) { }
        return false;
    }

    public boolean isContinuous() {
        return ca != null || cb != null;
    }

    public String describe() {
        return (isContinuous() ? "continuous" : "position")
                + " [" + nameA + (nameB != null ? ", " + nameB : "") + "]";
    }

    /** Position mode: ask the turret for this angle. Actual motion is slew limited. */
    public void setAngleDeg(double deg) {
        targetDeg = INVERT ? -deg : deg;
        long now = System.nanoTime();
        double dt = slewNano == 0 ? 0 : Math.min((now - slewNano) / 1e9, 0.1);
        slewNano = now;
        if (!slewInit) {
            cmdDeg = targetDeg;      // never yank the servo on the first command
            slewInit = true;
        }
        cmdDeg = TurretSlew.step(cmdDeg, targetDeg, SLEW_DEG_PER_SEC, dt);

        double pos = SERVO_CENTER + cmdDeg / SERVO_DEG_PER_UNIT;
        if (ONLY != 2) write(a, pos, true);
        if (ONLY != 1) write(b, MIRROR_B ? 1 - pos : pos, false);
    }

    private void write(Servo servo, double pos, boolean isA) {
        if (servo == null) return;
        double last = isA ? lastPosA : lastPosB;
        if (!Double.isNaN(last) && Math.abs(pos - last) < WRITE_EPSILON) return;
        servo.setPosition(pos);
        if (isA) lastPosA = pos; else lastPosB = pos;
    }

    /** Where the slew limiter currently is, degrees. */
    public double commandedDeg() {
        return cmdDeg;
    }

    /** Continuous mode: +power spins one way, -power the other, 0 stops. */
    public void setPower(double power) {
        double p = INVERT ? -power : power;
        if (ca != null && ONLY != 2) ca.setPower(p);
        if (cb != null && ONLY != 1) cb.setPower(MIRROR_B ? -p : p);
        // Same thing for a Servo-configured device that is physically continuous.
        if (SERVO_IS_CONTINUOUS) writePositionServos(0.5 + 0.5 * clamp(p, -1, 1));
    }

    private void writePositionServos(double pos) {
        if (ONLY != 2) write(a, pos, true);
        if (ONLY != 1) write(b, MIRROR_B ? 1 - pos : pos, false);
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    /** Port numbers of servo A / B (-1 if missing), for telemetry diagnostics. */
    public int portA() {
        return a != null ? a.getPortNumber() : (ca != null ? ca.getPortNumber() : -1);
    }

    public int portB() {
        return b != null ? b.getPortNumber() : (cb != null ? cb.getPortNumber() : -1);
    }

    /** Position of servo A (position mode) or last power (continuous mode), for telemetry. */
    public double reported() {
        if (a != null) return a.getPosition();
        if (ca != null) return ca.getPower();
        return 0;
    }

    /** Position/power of servo B, for telemetry. */
    public double reportedB() {
        if (b != null) return b.getPosition();
        if (cb != null) return cb.getPower();
        return 0;
    }

    public void stop() {
        if (ca != null) ca.setPower(0);
        if (cb != null) cb.setPower(0);
        // Position servos at centre = standstill for a continuous-mode servo.
        if (SERVO_IS_CONTINUOUS) writePositionServos(0.5);
        slewNano = 0;
        slewInit = false;
    }
}
