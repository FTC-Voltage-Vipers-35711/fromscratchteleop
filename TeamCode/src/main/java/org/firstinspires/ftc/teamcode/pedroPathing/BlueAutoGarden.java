package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import java.util.Arrays;
import java.util.List;

/**
 * BLUE 1-Tip Autonomous (Garden Spawn):
 * Exact X-mirror of Red 1-Tip Garden (x -> 144 - x, heading -> 180 - heading) so the robot
 * still starts with turret facing the Blue hive (+Y, h=270 deg), clears the wall (+14 in),
 * turns 90 deg CCW to face the RIGHT wall (0 deg) for Blue Flower 1, tips/intakes, pulls out,
 * and parks on the Blue side (128, 118, 0 deg).
 */
@Autonomous(name = "Blue Auto (Garden)", group = "1 Match")
public class BlueAutoGarden extends NewRobotAutoBase {
    @Override protected boolean isBlue() { return true; }
    @Override protected boolean mirrorPaths() { return true; }
    @Override protected String autoName() { return "Blue 1-Tip Garden"; }

    @Override protected double[] startPoseCoords() {
        return new double[]{56, 8, 270};
    }

    @Override protected List<Step> buildSteps() {
        return Arrays.asList(
                // 1. Preload shot
                Step.shoot("1 Preload Shot", 2.5),

                // 2. Move toward hive a teeny bit + drop flower mech
                Step.drive("2 Clear Wall", 56, 22, 270, 0.70, false, 2.5),
                Step.flowerDown("3 Flower Down"),

                // 3. Approach Flower 1 (y=52: nudged 4 in left from 56 when facing left wall),
                //    tip & intake, slowly back out, then raise flower mech
                Step.drive("4 Align F1", 32, 52, 180, 0.75, true, 3.0),
                Step.drive("5 Tip F1", 15, 52, 180, 0.38, true, 2.5),
                Step.waitStep("6 Intake F1", 0.65, true),
                Step.drive("7 Pull Out F1", 38, 52, 180, 0.35, true, 3.0),
                Step.flowerUp("8 Flower Up"),

                // 4. Park deeper inside the parking zone so it counts cleanly
                Step.drive("9 Park", 16, 118, 180, 0.80, false, 3.5)
        );
    }
}
