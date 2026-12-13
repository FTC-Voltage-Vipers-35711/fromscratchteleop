package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

/**
 * Blocker Bench — fine-tune OPEN (released, ~90 deg) and CLOSED (hold B, to the right).
 *
 * Direction on this linkage:
 *   higher value = LEFT
 *   lower value  = RIGHT
 *
 * Controls (Gamepad 1 OR Gamepad 2):
 *   (released)          Goes to OPEN   (starts at 0.52 — a little left of 0.45)
 *   Hold B              Goes to CLOSED (starts at 0.10 — to the right)
 *   D-pad LEFT          Nudge active position LEFT  (+0.01)
 *   D-pad RIGHT         Nudge active position RIGHT (-0.01)
 */
@Disabled
@TeleOp(name = "Blocker Bench", group = "9 Diagnostics")
public class BlockerBench extends OpMode {

    private Servo intakeBlocker;

    private double openPos   = 0.630; // tuned OPEN
    private double closedPos = 0.310; // tuned CLOSED

    private boolean prevLeft = false;
    private boolean prevRight = false;

    @Override
    public void init() {
        intakeBlocker = hardwareMap.servo.get("intakeBlocker");
        telemetry.addData("OPEN (released)", "%.3f", openPos);
        telemetry.addData("CLOSED (hold B)", "%.3f", closedPos);
        telemetry.addLine("Hold B = CLOSED | Release = OPEN | D-pad L/R = nudge active pos");
        telemetry.update();
    }

    @Override
    public void loop() {
        boolean holdB = gamepad1.b || gamepad2.b;
        boolean dLeft  = gamepad1.dpad_left  || gamepad2.dpad_left;
        boolean dRight = gamepad1.dpad_right || gamepad2.dpad_right;

        // Nudge whichever position is currently active (OPEN when released, CLOSED when holding B)
        double delta = 0.0;
        if (dLeft && !prevLeft)   delta =  0.01; // higher = LEFT
        if (dRight && !prevRight) delta = -0.01; // lower  = RIGHT
        prevLeft  = dLeft;
        prevRight = dRight;

        if (delta != 0.0) {
            if (holdB) {
                closedPos = Range.clip(closedPos + delta, 0.0, 1.0);
                SimpleCompTeleOp.BLOCKER_CLOSED = closedPos;
            } else {
                openPos = Range.clip(openPos + delta, 0.0, 1.0);
                SimpleCompTeleOp.BLOCKER_OPEN = openPos;
            }
        }

        double cmd = holdB ? closedPos : openPos;
        intakeBlocker.setPosition(cmd);

        telemetry.addData("Active", holdB ? "CLOSED (holding B)" : "OPEN (released)");
        telemetry.addData("OPEN pos", "%.3f  (dpad L/R while released)", openPos);
        telemetry.addData("CLOSED pos", "%.3f  (dpad L/R while holding B)", closedPos);
        telemetry.update();
    }
}
