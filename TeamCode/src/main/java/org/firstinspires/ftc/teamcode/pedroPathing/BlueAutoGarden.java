package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * BLUE, garden spawn. Same waypoints as Red Garden (start bottom-left, travel LEFT); only the
 * hive it shoots at is blue. No mirroring.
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
        // Same geometry as Red Garden: start bottom-left facing +Y, travel LEFT (-x). Only the
        // hive differs (blue tags / blue DIST_K). Confirmed on the field 2026-11-21: the robot
        // goes left, not right.
        return new double[][]{
                {56, 8, 90},          // bottom-left, facing +Y
                {22, 47.01, 180},     // up and to the left
                {9.03, 96.52, 285},   // top-left
        };
    }
}
