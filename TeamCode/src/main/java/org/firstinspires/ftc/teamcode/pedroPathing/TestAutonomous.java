package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** RED alliance version of the test autonomous (paths exactly as drawn in the visualizer). */
@Autonomous(name = "Test Autonomous (Red)", group = "Autonomous")
public class TestAutonomous extends TestAutonomousBase {
    @Override
    protected boolean isBlue() {
        return false;
    }
}
