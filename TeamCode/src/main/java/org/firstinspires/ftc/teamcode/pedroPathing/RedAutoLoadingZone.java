package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** RED, loading-zone spawn. */
@Autonomous(name = "Red Auto (Loading Zone)", group = "Autonomous")
public class RedAutoLoadingZone extends AutoPathBase {
    @Override protected boolean shootsFirst() { return true; }
    @Override protected double finalExtendIn() { return -8.0; }   // stop 8 in short of the wall
    @Override protected double alignIn() { return 0.8; }          // tighter, faster turn
    @Override protected double autoAimOffsetDeg() { return 2.0; } // nudge off the right edge
    @Override protected double autoRpmTrim() { return -340.0; }   // ~0.1 power slower
    @Override protected double viaExtendIn() { return 2.0; }      // 2 in further before the turn
    @Override protected double waitForTagS() { return 15.0; }   // wait for the hive tag, then decide
    @Override protected boolean isBlue() { return false; }
    @Override protected String autoName() { return "Red Loading Zone"; }
    @Override protected double[][] waypoints() {
        return new double[][]{
                {61, 132, 270},
                {61, 120, 270},
                {14, 120, 180},
        };
    }
}
