package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.DcMotorEx;

/**
 * Prints what Pedro commands each drive motor for a pure forward / strafe / turn.
 * ROBOT ON BLOCKS. Hold: A = forward, X = strafe left, B = turn left (counterclockwise).
 * Expected logical powers (Motor Direction Test says + = wheel rolls forward):
 *   forward : FL+ FR+ BL+ BR+
 *   strafe L: FL- FR+ BL+ BR-
 *   turn  L : FL- FR+ BL- BR+      (left side backward, right side forward)
 * Report the numbers shown for each, and which way each wheel physically rolls.
 */
@Disabled
@TeleOp(name = "Drive Mix Diagnostic", group = "9 Diagnostics")
public class DriveMixDiagnostic extends OpMode {
    private static final double P = 0.3;
    private Follower follower;
    private DcMotorEx fl, fr, bl, br;

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(new Pose(0, 0, 0));
        fl = hardwareMap.get(DcMotorEx.class, "front_left_motor");
        fr = hardwareMap.get(DcMotorEx.class, "back_left_motor");
        bl = hardwareMap.get(DcMotorEx.class, "front_right_motor");
        br = hardwareMap.get(DcMotorEx.class, "back_right_motor");
    }

    @Override
    public void start() {
        follower.startTeleopDrive(true);
    }

    @Override
    public void loop() {
        double f = gamepad1.a ? P : 0, s = gamepad1.x ? P : 0, t = gamepad1.b ? P : 0;
        follower.setTeleOpDrive(f, s, t, true);
        follower.update();
        telemetry.addData("cmd forward/strafeL/turnL", "%.2f / %.2f / %.2f", f, s, t);
        telemetry.addData("FL", "%.2f  dir=%s", fl.getPower(), fl.getDirection());
        telemetry.addData("FR", "%.2f  dir=%s", fr.getPower(), fr.getDirection());
        telemetry.addData("BL", "%.2f  dir=%s", bl.getPower(), bl.getDirection());
        telemetry.addData("BR", "%.2f  dir=%s", br.getPower(), br.getDirection());
        telemetry.update();
    }

    @Override
    public void stop() {
        if (follower != null) follower.breakFollowing();
    }
}
