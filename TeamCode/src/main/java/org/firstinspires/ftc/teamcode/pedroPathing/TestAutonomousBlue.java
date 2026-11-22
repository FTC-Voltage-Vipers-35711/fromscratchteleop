package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * BLUE alliance version of the test autonomous: the red paths mirrored across the field's
 * vertical center line (x -> 144 - x, heading -> 180 deg - heading).
 */
// unregistered: superseded by Blue Auto (Garden) / Blue Auto (Loading Zone).
public class TestAutonomousBlue extends TestAutonomousBase {
    @Override
    protected boolean isBlue() {
        return true;
    }
}
