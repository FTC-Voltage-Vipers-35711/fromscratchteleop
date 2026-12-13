package org.firstinspires.ftc.teamcode.pedroPathing;

import android.util.Log;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import java.io.File;
import java.io.FileWriter;
import java.io.PrintWriter;
import java.util.Locale;

/**
 * Positional Turret Bench for "turretServoLeft" and "turretServoRight".
 *
 * Moves incrementally and HOLDS its position when you let go of D-pad!
 *
 * Controls (Gamepad 1 OR Gamepad 2):
 *   D-pad LEFT / RIGHT  Move turret smoothly left / right (+/- 0.01) and HOLD
 *   D-pad UP / DOWN     Fine nudge (+/- 0.002)
 *   A                   Save current position as HOME (Init start position)
 *   B                   Jump to saved HOME position to test
 *   LB / RB             Save current position as MIN / MAX limit
 *   Y                   Toggle MIRROR_RIGHT (if the 2 servos fight each other)
 *   X                   Isolate: BOTH -> LEFT ONLY -> RIGHT ONLY
 */
@Disabled
@TeleOp(name = "Turret Bench", group = "9 Diagnostics")
public class TurretBench extends OpMode {

    static final double STEP_COARSE = 0.01;
    static final double STEP_FINE   = 0.002;
    static final long   REPEAT_MS   = 60;
    static final String SAVE_PATH   = "/sdcard/FIRST/turret_positions.txt";

    private Servo turretLeft;
    private Servo turretRight;

    private double pos = SimpleCompTeleOp.TURRET_HOME;
    private boolean armed = false; // NEVER moves turret on Init or Start until you press D-pad or B
    private boolean mirrorRight = SimpleCompTeleOp.TURRET_MIRROR_RIGHT;
    private int mode = 0; // 0 = BOTH, 1 = LEFT ONLY, 2 = RIGHT ONLY

    private long lastStepMs = 0;
    private boolean prevA, prevB, prevY, prevX, prevLB, prevRB;
    private String status = "Use D-pad L/R to move & hold | A=save HOME";

    @Override
    public void init() {
        turretLeft  = getServo("turretServoLeft",  "turret_servo_a", "left_turret");
        turretRight = getServo("turretServoRight", "turret_servo_b", "right_turret");
        pos = SimpleCompTeleOp.TURRET_HOME;
        armed = false;

        telemetry.addData("Left / Right", (turretLeft != null ? "OK" : "MISSING")
                + " / " + (turretRight != null ? "OK" : "MISSING"));
        telemetry.addData("HOME", "%.3f  (MIN=%.3f  MAX=%.3f)",
                SimpleCompTeleOp.TURRET_HOME, SimpleCompTeleOp.TURRET_MIN, SimpleCompTeleOp.TURRET_MAX);
        telemetry.addLine("L/R=move | U/D=fine | A=save HOME | B=go HOME | LB/RB=min/max | Y=mirror");
        telemetry.update();
    }

    @Override
    public void loop() {
        long now = System.currentTimeMillis();

        boolean dLeft  = gamepad1.dpad_left  || gamepad2.dpad_left;
        boolean dRight = gamepad1.dpad_right || gamepad2.dpad_right;
        boolean dUp    = gamepad1.dpad_up    || gamepad2.dpad_up;
        boolean dDown  = gamepad1.dpad_down  || gamepad2.dpad_down;
        boolean a      = gamepad1.a          || gamepad2.a;
        boolean b      = gamepad1.b          || gamepad2.b;
        boolean y      = gamepad1.y          || gamepad2.y;
        boolean x      = gamepad1.x          || gamepad2.x;
        boolean lb     = gamepad1.left_bumper  || gamepad2.left_bumper;
        boolean rb     = gamepad1.right_bumper || gamepad2.right_bumper;

        // Smoothly move and HOLD wherever you release! (higher = LEFT, lower = RIGHT)
        if ((dLeft || dRight || dUp || dDown) && (now - lastStepMs >= REPEAT_MS)) {
            armed = true;
            lastStepMs = now;
            if (dLeft)  pos += STEP_COARSE;
            if (dRight) pos -= STEP_COARSE;
            if (dUp)    pos += STEP_FINE;
            if (dDown)  pos -= STEP_FINE;
            pos = Range.clip(pos, 0.0, 1.0);
        }

        if (a && !prevA) {
            SimpleCompTeleOp.TURRET_HOME = pos;
            saveToFile();
            gamepad1.rumble(120);
            status = String.format(Locale.US, "SAVED HOME = %.3f", pos);
        }
        if (b && !prevB) {
            armed = true;
            pos = SimpleCompTeleOp.TURRET_HOME;
            status = String.format(Locale.US, "JUMPED -> HOME (%.3f)", pos);
        }
        if (lb && !prevLB) {
            SimpleCompTeleOp.TURRET_MIN = pos;
            saveToFile();
            gamepad1.rumble(100);
            status = String.format(Locale.US, "SAVED MIN = %.3f", pos);
        }
        if (rb && !prevRB) {
            SimpleCompTeleOp.TURRET_MAX = pos;
            saveToFile();
            gamepad1.rumble(100);
            status = String.format(Locale.US, "SAVED MAX = %.3f", pos);
        }
        if (y && !prevY) {
            mirrorRight = !mirrorRight;
            SimpleCompTeleOp.TURRET_MIRROR_RIGHT = mirrorRight;
            saveToFile();
            status = "MIRROR_RIGHT = " + mirrorRight;
        }
        if (x && !prevX) {
            mode = (mode + 1) % 3;
        }

        prevA = a; prevB = b; prevY = y; prevX = x; prevLB = lb; prevRB = rb;

        double leftCmd  = pos;
        double rightCmd = mirrorRight ? (1.0 - pos) : pos;

        if (armed) {
            if (turretLeft  != null && mode != 2) turretLeft.setPosition(leftCmd);
            if (turretRight != null && mode != 1) turretRight.setPosition(rightCmd);
        }

        String modeLabel = (mode == 0) ? "BOTH" : (mode == 1) ? "LEFT ONLY" : "RIGHT ONLY";
        telemetry.addData("Live Position", "%.3f  (L=%.3f, R=%.3f)", pos, leftCmd, rightCmd);
        telemetry.addData("HOME (A=save, B=go)", "%.3f", SimpleCompTeleOp.TURRET_HOME);
        telemetry.addData("Limits (LB / RB)", "MIN=%.3f   MAX=%.3f",
                SimpleCompTeleOp.TURRET_MIN, SimpleCompTeleOp.TURRET_MAX);
        telemetry.addData("Mirror (Y) / Mode (X)", mirrorRight + " / " + modeLabel);
        telemetry.addData("Status", status);
        telemetry.update();
    }

    private void saveToFile() {
        String text = String.format(Locale.US,
                "TURRET_HOME = %.3f\nTURRET_MIN = %.3f\nTURRET_MAX = %.3f\nTURRET_MIRROR_RIGHT = %s\n",
                SimpleCompTeleOp.TURRET_HOME,
                SimpleCompTeleOp.TURRET_MIN,
                SimpleCompTeleOp.TURRET_MAX,
                mirrorRight);
        Log.i("TURRET_BENCH", text.replace("\n", "  "));
        try {
            File file = new File(SAVE_PATH);
            File parent = file.getParentFile();
            if (parent != null && !parent.exists()) parent.mkdirs();
            try (PrintWriter out = new PrintWriter(new FileWriter(file, false))) {
                out.print(text);
            }
        } catch (Exception e) {
            status = "SAVE ERR: " + e.getMessage();
            Log.e("TURRET_BENCH", "Save failed", e);
        }
    }

    private Servo getServo(String... names) {
        for (String name : names) {
            try {
                Servo s = hardwareMap.get(Servo.class, name);
                if (s instanceof PwmControl) {
                    try { ((PwmControl) s).setPwmRange(new PwmControl.PwmRange(500, 2500)); }
                    catch (Exception ignored) { }
                }
                return s;
            } catch (Exception ignored) { }
        }
        return null;
    }
}
