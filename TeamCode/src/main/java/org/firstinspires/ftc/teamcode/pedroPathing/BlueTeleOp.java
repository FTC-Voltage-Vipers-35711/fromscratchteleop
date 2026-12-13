package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

/**
 * Final match TeleOp, BLUE alliance.
 *
 * gamepad 1 = operator (turret, shooter, intake)   gamepad 2 = driver (movement only).
 * Everything else lives in {@link CompetitionTeleOp}; this class only pins the alliance so a
 * match cannot be started against the wrong hive.
 */
@Disabled
@TeleOp(name = "Blue TeleOp", group = "1 Match")
public class BlueTeleOp extends CompetitionTeleOp {

    @Override
    public void init() {
        ALLIANCE = Alliance.BLUE;
        AIM_AVERAGE_TAGS = true;          // aim at the midpoint between the two tag pairs
        super.init();
    }
}
