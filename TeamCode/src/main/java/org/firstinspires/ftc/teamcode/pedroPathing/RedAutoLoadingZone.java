package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** RED, loading-zone spawn. */
@Autonomous(name = "Red Auto (Loading Zone)", group = "1 Match")
public class RedAutoLoadingZone extends NewRobotAutoBase {
    @Override protected boolean shootsFirst() { return true; }
    @Override protected double finalExtendIn() { return -8.0; }   // stop 8 in short of the wall
    @Override protected double viaExtendIn() { return 0.0; }
    @Override protected boolean isBlue() { return false; }
    @Override protected String autoName() { return "Red Loading Zone"; }
    @Override protected double[][] waypoints() {
        // Headings flipped 180 deg so turret (back) faces the hive and intake (front) faces the wall.
        return new double[][]{
                {61, 132, 90},
                {61, 120, 90},
                {14, 120, 0},
        };
    }
}
