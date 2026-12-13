package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

/**
 * New Robot TeleOp, BLUE alliance (tracks midpoint of BLUE_HIVE_TAGS 38-45).
 */
@Disabled
@TeleOp(name = "New Robot Blue TeleOp", group = "1 Match")
public class NewRobotBlueTeleOp extends NewRobotTeleOp {

    @Override
    public void runOpMode() {
        ALLIANCE = Alliance.BLUE;
        AIM_AVERAGE_TAGS = true;
        super.runOpMode();
    }
}
