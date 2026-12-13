package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** BLUE, loading-zone spawn: the red waypoints mirrored across the field centre line. */
@Autonomous(name = "Blue Auto (Loading Zone)", group = "1 Match")
public class BlueAutoLoadingZone extends NewRobotAutoBase {
    @Override protected boolean shootsFirst() { return true; }
    @Override protected double finalExtendIn() { return -7.0; }   // stop 7 in short of the wall
    @Override protected double viaExtendIn() { return 0.0; }
    @Override protected boolean isBlue() { return true; }
    @Override protected boolean rotate180() { return true; }      // half-turn: start at (83,12) facing +90
    @Override protected String autoName() { return "Blue Loading Zone"; }
    @Override protected double[][] waypoints() {
        // Headings flipped 180 deg so turret (back) faces the hive and intake (front) faces the wall.
        return new double[][]{
                {61, 132, 90},
                {61, 120, 90},
                {14, 120, 0},
        };
    }
}
