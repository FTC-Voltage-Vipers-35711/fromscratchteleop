package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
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

    // Position mode mapping: servo value = CENTER + deg / DEG_PER_UNIT
    public static double SERVO_CENTER = 0.5;
    public static double SERVO_DEG_PER_UNIT = 180;

    private Servo a, b;
    private CRServo ca, cb;
    private String nameA, nameB;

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

    /** Position mode: aim the turret at this angle. 0 = whatever SERVO_CENTER means. */
    public void setAngleDeg(double deg) {
        double pos = SERVO_CENTER + deg / SERVO_DEG_PER_UNIT;
        if (a != null) a.setPosition(pos);
        if (b != null) b.setPosition(MIRROR_B ? 1 - pos : pos);
    }

    /** Continuous mode: +power spins one way, -power the other, 0 stops. */
    public void setPower(double power) {
        if (ca != null) ca.setPower(power);
        if (cb != null) cb.setPower(MIRROR_B ? -power : power);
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
    }
}
