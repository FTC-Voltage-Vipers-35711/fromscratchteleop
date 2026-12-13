package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Red Alliance version of SimpleCompTeleOp (tracks RED_HIVE_TAGS 30-37 and uses DIST_K_RED).
 */
@TeleOp(name = "Simple Comp TeleOp (Red)", group = "1 Match")
public class SimpleCompRedTeleOp extends SimpleCompTeleOp {
    @Override
    public void init() {
        isRedAlliance = true;
        super.init();
    }
}
