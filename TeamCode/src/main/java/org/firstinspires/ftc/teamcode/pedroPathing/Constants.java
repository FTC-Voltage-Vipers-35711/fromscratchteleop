package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.constants.PinpointConstants;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {

    // =====================================================================
    //  FOLLOWER
    //  After tuning, add the tuner results here, e.g.:
    //      .mass(10)                              // robot mass in kg
    //      .forwardZeroPowerAcceleration(-30)     // ForwardZeroPowerAccelerationTuner
    //      .lateralZeroPowerAcceleration(-60)     // LateralZeroPowerAccelerationTuner
    // =====================================================================
    public static FollowerConstants followerConstants = new FollowerConstants()
            .mass(6.35)                              // ~14 lb with battery (13-15 lb) in kg
            .forwardZeroPowerAcceleration(-31.85)    // Forward Zero Power Acceleration Tuner (1 run)
            .lateralZeroPowerAcceleration(-53);      // Lateral Zero Power Acceleration Tuner (1 run)

    // =====================================================================
    //  DRIVETRAIN
    //  Names must match the Driver Station robot configuration exactly.
    //  After tuning, add:  .xVelocity(...)  and  .yVelocity(...)
    // =====================================================================
    public static MecanumConstants driveConstants = new MecanumConstants()
            .maxPower(1)
            // Names do NOT match physical corners on this robot (verified 11-14 with Motor Direction Test):
            //   front_left_motor = front-left,  front_right_motor = BACK-left,
            //   back_left_motor  = FRONT-right, back_right_motor  = back-right.
            // Pedro slots point at the real corners. Each motor keeps the direction that rolls its
            // wheel forward on +power (all four roll forward on A in Drive Mix Diagnostic).
            .leftFrontMotorName("front_left_motor")
            .leftRearMotorName("front_right_motor")
            .rightFrontMotorName("back_left_motor")
            .rightRearMotorName("back_right_motor")
            .leftFrontMotorDirection(DcMotorSimple.Direction.REVERSE)   // front_left_motor
            .leftRearMotorDirection(DcMotorSimple.Direction.FORWARD)    // front_right_motor
            .rightFrontMotorDirection(DcMotorSimple.Direction.FORWARD)  // back_left_motor
            .rightRearMotorDirection(DcMotorSimple.Direction.FORWARD)   // back_right_motor
            // BRAKE on release: FLOAT lets a 14 lb mecanum coast, which drivers read as "it keeps going".
            .useBrakeModeInTeleOp(true)
            .xVelocity(77)    // Forward Velocity Tuner (in/s), 11-14 after motor-corner fix + ramp (was 62)
            .yVelocity(47);   // Lateral Velocity Tuner (in/s); strafes ~76% of forward speed, drifts ~13 deg

    // =====================================================================
    //  goBILDA PINPOINT (2 odometry pods)
    //    Forward pod -> X port on the Pinpoint
    //    Strafe pod  -> Y port on the Pinpoint
    //
    //  POD OFFSETS (inches, from robot center to the pod wheel):
    //    forwardPodY = how far LEFT (+) or RIGHT (-) the forward (X) pod is
    //    strafePodX  = how far FORWARD (+) or BACK (-) the strafe (Y) pod is
    //
    //  POD TYPE: goBILDA_4_BAR_POD or goBILDA_SWINGARM_POD
    //
    //  DIRECTIONS: set with LocalizationTest (push robot by hand):
    //    push forward -> X goes UP    (else flip forwardEncoderDirection)
    //    push left    -> Y goes UP    (else flip strafeEncoderDirection)
    //  Flip = change FORWARD to REVERSED.
    // =====================================================================
    public static PinpointConstants localizerConstants = new PinpointConstants()
            .hardwareMapName("pc")
            .distanceUnit(DistanceUnit.INCH)
            .forwardPodY(4.25)  // measured 5.5; half-turn Y was +4.98 at 5.5 and -5.00 at 3.0 -> zero crossing ~4.25
            .strafePodX(-3.75)  // strafe pod is 11.5 in from front; center is 7.75 in from front -> 3.75 in BEHIND center
            .encoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD)
            .forwardEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD)
            .strafeEncoderDirection(GoBildaPinpointDriver.EncoderDirection.REVERSED); // pushing left made Y go down -> flipped

    public static PathConstraints pathConstraints = new PathConstraints(0.99, 100, 1, 1);

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(followerConstants, hardwareMap)
                .pathConstraints(pathConstraints)
                .mecanumDrivetrain(driveConstants)
                .pinpointLocalizer(localizerConstants)
                .build();
    }

}