package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * BLUE, garden spawn. Own waypoints, no mirroring: the robot starts bottom-left and works toward
 * the top-right, which is the direction the drive team actually drives it on this field.
 */
@Autonomous(name = "Blue Auto (Garden)", group = "Autonomous")
public class BlueAutoGarden extends AutoPathBase {
    @Override protected boolean isBlue() { return true; }

    /** Blue hive tags and blue DIST_K, but the waypoints below are already blue-side. */
    @Override protected boolean mirrorPaths() { return false; }

    @Override protected boolean shootsFirst() { return true; }   // spin up + shoot the preload, then drive
    @Override protected double finalExtendIn() { return 4.0; }   // finish inside parking

    @Override protected String autoName() { return "Blue Garden"; }

    @Override protected double[][] waypoints() {
        return new double[][]{
                {56, 8, 90},          // bottom-left, facing +Y
                {122, 47.01, 180},    // across to the right
                {135, 96.52, 285},    // top-right
        };
    }
}
