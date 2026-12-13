package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import java.util.Arrays;
import java.util.List;

/**
 * BLUE 1-Tip Autonomous (Garden Spawn):
 * Same geometry as Red 1-Tip Garden (no path mirroring), using Blue hive tags & Blue DIST_K.
 */
@Autonomous(name = "Blue Auto (Garden)", group = "1 Match")
public class BlueAutoGarden extends NewRobotAutoBase {
    @Override protected boolean isBlue() { return true; }
    @Override protected boolean mirrorPaths() { return false; }
    @Override protected String autoName() { return "Blue 1-Tip Garden"; }

    @Override protected double[] startPoseCoords() {
        return new double[]{56, 8, 270};
    }

    @Override protected List<Step> buildSteps() {
        return Arrays.asList(
                // 1. Preload shot
                Step.shoot("1 Preload Shot", 2.5),

                // 2. Move toward hive a teeny bit while flushing any clogged balls + drop flower mech
                Step.driveFlush("2 Clear Wall + Flush", 56, 22, 270, 0.70, 2.5),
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
