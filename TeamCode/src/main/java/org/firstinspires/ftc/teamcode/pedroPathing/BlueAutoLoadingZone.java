package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * BLUE, loading-zone spawn:
 *   1. Waits up to 15s for Blue hive AprilTag(s). If seen, shoots preload then parks;
 *      if no tag appears in 15s, skips shooting and drives straight to parking.
 *   2. Parks deeper forward (-Y) and to the left (+X) when viewed from the opposite side: (132, 16, 180 deg).
 */
@Autonomous(name = "Blue Auto (Loading Zone)", group = "1 Match")
public class BlueAutoLoadingZone extends NewRobotAutoBase {
    @Override protected boolean shootsFirst() { return true; }
    @Override protected double waitForTagS() { return 15.0; }     // wait up to 15s for AprilTag; skip shot if none
    @Override protected double finalExtendIn() { return 0.0; }
    @Override protected double viaExtendIn() { return 0.0; }
    @Override protected boolean isBlue() { return true; }
    @Override protected boolean mirrorPaths() { return false; }   // explicit Blue-side coordinates below
    @Override protected String autoName() { return "Blue Loading Zone"; }
    @Override protected double[][] waypoints() {
        // Explicit Blue Loading Zone coordinates (intake facing bottom wall -Y=270 deg, turret facing hive +Y):
        //   Start: (83, 12, 270)
        //   Clear wall: (83, 24, 270)
        //   Park: (132, 16, 180) — +9 in left (+X) & +8 in deeper forward (-Y) from opposite-side view vs (123, 24)
        return new double[][]{
                {83, 12, 270},
                {83, 24, 270},
                {132, 16, 180},
        };
    }
}
