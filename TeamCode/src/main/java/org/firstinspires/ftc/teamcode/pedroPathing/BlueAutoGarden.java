package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** BLUE, garden spawn: the red waypoints mirrored across the field centre line. */
@Autonomous(name = "Blue Auto (Garden)", group = "Autonomous")
public class BlueAutoGarden extends AutoPathBase {
    @Override protected boolean isBlue() { return true; }
    @Override protected boolean mirrorY() { return true; }   // opposite END of the field: start (56,136)
    @Override protected boolean shootsFirst() { return true; }   // spin up + shoot the preload, then drive
    @Override protected double finalExtendIn() { return 4.0; }   // finish inside parking
    @Override protected String autoName() { return "Blue Garden"; }
    @Override protected double[][] waypoints() {
        return new double[][]{
                {56, 8, 90},
                {22, 47.01, 180},
                {9.03, 96.52, 285},
        };
    }
}
