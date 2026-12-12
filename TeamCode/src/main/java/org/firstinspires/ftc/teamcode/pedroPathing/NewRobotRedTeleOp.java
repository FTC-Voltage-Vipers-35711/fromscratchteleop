package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * New Robot TeleOp, RED alliance (tracks midpoint of RED_HIVE_TAGS 30-37).
 */
@TeleOp(name = "New Robot Red TeleOp", group = "1 Match")
public class NewRobotRedTeleOp extends NewRobotTeleOp {

    @Override
    public void runOpMode() {
        ALLIANCE = Alliance.RED;
        AIM_AVERAGE_TAGS = true;
        super.runOpMode();
    }
}
