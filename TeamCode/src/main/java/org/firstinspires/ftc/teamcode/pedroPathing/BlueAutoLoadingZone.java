package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** BLUE, loading-zone spawn: the red waypoints mirrored across the field centre line. */
@Autonomous(name = "Blue Auto (Loading Zone)", group = "Autonomous")
public class BlueAutoLoadingZone extends AutoPathBase {
    @Override protected boolean shootsFirst() { return true; }
    @Override protected double finalExtendIn() { return -5.0; }   // stop 5 in short of the wall
    @Override protected double alignIn() { return 0.8; }          // tighter, faster turn
    @Override protected double autoAimOffsetDeg() { return 2.0; } // nudge off the right edge
    @Override protected double autoRpmTrim() { return 0.0; }      // power unchanged
    @Override protected double viaExtendIn() { return 0.0; }      // movement as before
    @Override protected double waitForTagS() { return 18.0; }   // wait for the hive tag, then decide
    @Override protected boolean isBlue() { return true; }
    @Override protected boolean rotate180() { return true; }   // half-turn: start at (83,12) facing +90
    @Override protected String autoName() { return "Blue Loading Zone"; }
    @Override protected double[][] waypoints() {
        return new double[][]{
                {61, 132, 270},
                {61, 120, 270},
                {14, 120, 180},
        };
    }
}
