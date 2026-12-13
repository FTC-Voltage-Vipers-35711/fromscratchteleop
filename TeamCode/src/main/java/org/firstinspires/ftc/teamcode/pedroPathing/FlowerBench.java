package org.firstinspires.ftc.teamcode.pedroPathing;

import android.util.Log;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import java.io.File;
import java.io.FileWriter;
import java.io.PrintWriter;
import java.util.Locale;

/**
 * Simple Flower Bench ("flowerServo").
 *
 * Starts fresh at 0.000 on init (ignores all old saved values).
 *
 * Controls (Gamepad 1 OR Gamepad 2):
 *   D-pad UP / DOWN     Slowly move +0.01 / -0.01
 *   D-pad RIGHT / LEFT  Fine nudge  +0.002 / -0.002
 *   RB (Right Bumper)   Save current position as UP (Pos 1)
 *   LB (Left Bumper)    Save current position as DOWN (Pos 2)
 *   A                   Test jump to saved UP (only after saving)
 *   B                   Test jump to saved DOWN (only after saving)
 */
@TeleOp(name = "Flower Bench", group = "9 Diagnostics")
public class FlowerBench extends OpMode {

    static final double STEP_SLOW = 0.01;
    static final double STEP_FINE = 0.002;
    static final long   REPEAT_MS = 150;
    static final String SAVE_PATH = "/sdcard/FIRST/flower_positions.txt";

    private Servo flower;
    private double pos = 0.0;
    private double savedUp = -1;
    private double savedDown = -1;

    private long lastStepMs = 0;
    private boolean prevA, prevB, prevLB, prevRB;
    private String status = "At 0.000 — use D-pad to move slowly";

    @Override
    public void init() {
        flower = getServo("flowerServo", "flower_mech", "servo5");
        pos = 0.0;
        savedUp = -1;
        savedDown = -1;

        if (flower != null) {
            flower.setPosition(0.0);
        }

        telemetry.addData("Flower Servo", flower != null ? "OK (set to 0.000)" : "NOT FOUND");
        telemetry.addLine("U/D=+-0.01  L/R=+-0.002  RB=save UP  LB=save DOWN  A/B=test");
        telemetry.update();
    }

    @Override
    public void loop() {
        long now = System.currentTimeMillis();

        boolean up    = gamepad1.dpad_up    || gamepad2.dpad_up;
        boolean down  = gamepad1.dpad_down  || gamepad2.dpad_down;
        boolean left  = gamepad1.dpad_left  || gamepad2.dpad_left;
        boolean right = gamepad1.dpad_right || gamepad2.dpad_right;
        boolean a     = gamepad1.a          || gamepad2.a;
        boolean b     = gamepad1.b          || gamepad2.b;
        boolean rb    = gamepad1.right_bumper || gamepad2.right_bumper;
        boolean lb    = gamepad1.left_bumper  || gamepad2.left_bumper;

        // Slowly move with D-pad
        if ((up || down || left || right) && (now - lastStepMs >= REPEAT_MS)) {
            lastStepMs = now;
            if (up)    pos += STEP_SLOW;
            if (down)  pos -= STEP_SLOW;
            if (right) pos += STEP_FINE;
            if (left)  pos -= STEP_FINE;
            pos = Range.clip(pos, 0.0, 1.0);
            status = String.format(Locale.US, "POS = %.3f", pos);
        }

        // Save UP (RB) / Save DOWN (LB)
        if (rb && !prevRB) {
            savedUp = pos;
            SimpleCompTeleOp.FLOWER_UP = pos;
            saveToFile();
            gamepad1.rumble(120);
            status = String.format(Locale.US, "SAVED UP = %.3f", pos);
        }
        if (lb && !prevLB) {
            savedDown = pos;
            SimpleCompTeleOp.FLOWER_DOWN = pos;
            saveToFile();
            gamepad1.rumble(120);
            status = String.format(Locale.US, "SAVED DOWN = %.3f", pos);
        }

        // Test jump only if saved this session
        if (a && !prevA && savedUp >= 0) {
            pos = savedUp;
            status = String.format(Locale.US, "JUMP -> UP (%.3f)", pos);
        }
        if (b && !prevB && savedDown >= 0) {
            pos = savedDown;
            status = String.format(Locale.US, "JUMP -> DOWN (%.3f)", pos);
        }

        prevA = a;
        prevB = b;
        prevRB = rb;
        prevLB = lb;

        if (flower != null) {
            flower.setPosition(pos);
        }

        telemetry.addData("Live Position", "%.3f", pos);
        telemetry.addData("Saved UP (RB / A)", savedUp >= 0 ? String.format(Locale.US, "%.3f", savedUp) : "not saved yet");
        telemetry.addData("Saved DOWN (LB / B)", savedDown >= 0 ? String.format(Locale.US, "%.3f", savedDown) : "not saved yet");
        telemetry.addData("Status", status);
        telemetry.addLine("U/D=+-0.01 | L/R=+-0.002 | RB=save UP | LB=save DOWN");
        telemetry.update();
    }

    private void saveToFile() {
        String line = String.format(Locale.US, "FLOWER_UP = %.3f\nFLOWER_DOWN = %.3f\n",
                savedUp, savedDown);
        Log.i("FLOWER_BENCH", line.replace("\n", "  "));
        try {
            File file = new File(SAVE_PATH);
            File parent = file.getParentFile();
            if (parent != null && !parent.exists()) parent.mkdirs();
            try (PrintWriter out = new PrintWriter(new FileWriter(file, false))) {
                out.print(line);
            }
        } catch (Exception e) {
            Log.e("FLOWER_BENCH", "Save failed", e);
        }
    }

    private Servo getServo(String... names) {
        for (String name : names) {
            try { return hardwareMap.get(Servo.class, name); }
            catch (Exception ignored) { }
        }
        return null;
    }
}
