package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Timed Flower Bench — tests full UP (OPEN) and full DOWN (CLOSED) using FLOWER_MOVE_MS (default 500ms).
 *
 * On Init: automatically runs UP for 500ms -> OPEN.
 *
 * Controls (Gamepad 1 OR Gamepad 2):
 *   D-pad UP            Run all the way UP (OPEN) for FLOWER_MOVE_MS, then stop
 *   D-pad DOWN          Run all the way DOWN (CLOSED) for FLOWER_MOVE_MS, then stop
 *   D-pad RIGHT / LEFT  Adjust FLOWER_MOVE_MS by +50 ms / -50 ms (updates SimpleCompTeleOp live!)
 */
@Disabled
@TeleOp(name = "Flower Bench", group = "9 Diagnostics")
public class FlowerBench extends OpMode {

    private Servo flowerServo;

    private double flowerCmd = SimpleCompTeleOp.FLOWER_STOP;
    private long flowerStopMs = 0;
    private boolean flowerMoving = false;
    private String flowerState = "OPEN";

    private boolean prevUp, prevDown, prevLeft, prevRight;

    @Override
    public void init() {
        flowerServo = hardwareMap.servo.get("flowerServo");
        startMove(SimpleCompTeleOp.FLOWER_UP, "OPENING", System.currentTimeMillis());
    }

    @Override
    public void init_loop() {
        updateTimer(System.currentTimeMillis());
        telemetry.addData("Flower", flowerState);
        telemetry.addData("Move Time", SimpleCompTeleOp.FLOWER_MOVE_MS + " ms");
        telemetry.update();
    }

    @Override
    public void loop() {
        long nowMs = System.currentTimeMillis();

        boolean up    = gamepad1.dpad_up    || gamepad2.dpad_up;
        boolean down  = gamepad1.dpad_down  || gamepad2.dpad_down;
        boolean left  = gamepad1.dpad_left  || gamepad2.dpad_left;
        boolean right = gamepad1.dpad_right || gamepad2.dpad_right;

        if (up)                  startMove(SimpleCompTeleOp.FLOWER_UP,   "OPENING", nowMs);
        else if (down)           startMove(SimpleCompTeleOp.FLOWER_DOWN, "CLOSING", nowMs);
        if (right && !prevRight) SimpleCompTeleOp.FLOWER_MOVE_MS += 50;
        if (left && !prevLeft)   SimpleCompTeleOp.FLOWER_MOVE_MS = Math.max(100, SimpleCompTeleOp.FLOWER_MOVE_MS - 50);

        prevUp    = up;
        prevDown  = down;
        prevLeft  = left;
        prevRight = right;

        updateTimer(nowMs);

        telemetry.addData("Flower", "%s (cmd=%.2f up=%b dn=%b)", flowerState, flowerCmd, up, down);
        telemetry.addData("Move Time (L/R +-50ms)", SimpleCompTeleOp.FLOWER_MOVE_MS + " ms");
        telemetry.addLine("D-pad UP = OPEN | D-pad DOWN = CLOSED");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (flowerServo != null) flowerServo.setPosition(SimpleCompTeleOp.FLOWER_STOP);
    }

    private void startMove(double cmd, String label, long nowMs) {
        flowerCmd = cmd;
        flowerStopMs = nowMs + SimpleCompTeleOp.FLOWER_MOVE_MS;
        flowerMoving = true;
        flowerState = label;
        if (flowerServo != null) flowerServo.setPosition(flowerCmd);
    }

    private void updateTimer(long nowMs) {
        if (flowerMoving) {
            if (nowMs >= flowerStopMs) {
                flowerMoving = false;
                flowerState = (flowerCmd == SimpleCompTeleOp.FLOWER_UP) ? "OPEN" : "CLOSED";
                flowerCmd = SimpleCompTeleOp.FLOWER_STOP;
            }
            if (flowerServo != null) flowerServo.setPosition(flowerCmd);
        }
    }
}
