package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** RED, garden spawn. Waypoints from the Pedro visualizer, headings are assigned by the base. */
@Autonomous(name = "Red Auto (Garden)", group = "Autonomous")
public class RedAutoGarden extends AutoPathBase {
    @Override protected boolean isBlue() { return false; }
    @Override protected boolean shootsFirst() { return true; }   // spin up + shoot the preload, then drive
    @Override protected double finalExtendIn() { return 9.0; }   // finish fully inside parking
    @Override protected String autoName() { return "Red Garden"; }
    @Override protected double[][] waypoints() {
        return new double[][]{
                {56, 8, 90},          // start, facing +Y
                {22, 47.01, 180},     // mid
                {9.03, 96.52, 285},   // end
        };
    }
}
