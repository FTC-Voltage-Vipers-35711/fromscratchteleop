package org.firstinspires.ftc.teamcode.pedroPathing;

import android.util.Log;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.List;

/**
 * Limelight Turret — turret-only aim test. No drivetrain, no shooter.
 *
 * Deliberately thin: it reads tags, hands the angle to TurretAim, and prints what happened.
 * All the aim logic lives in TurretAim, so this cannot drift out of sync with the TeleOp.
 *
 *   A = aim on/off
 *   dpad left / right = manual
 *   X = reset the aim state (drop the derivative, stop)
 *
 * Nothing is commanded before Start, and nothing is commanded in init: a start-up twitch is
 * servo firmware, not this code.
 */
@Configurable
@TeleOp(name = "Limelight Turret", group = "Vision")
public class LimelightTurret extends OpMode {

    public static String LIMELIGHT_NAME = "limelight";
    public static int PIPELINE = 1;
    /** Blue hive tags: 38 and 39, verified on the robot. */
    public static int[] HIVE_TAGS = {38, 39};
    public static int TARGET_TAG_ID = 0;          // 0 = biggest hive tag
    public static double AIM_OFFSET_DEG = 0;      // camera-to-barrel offset

    private Limelight3A limelight;
    private Turret turret;
    private final TurretAim aim = new TurretAim();

    private boolean aimEnabled = true;
    private double lastPower = Double.NaN;
    private long lastLogMs;

    private boolean haveTag;
    private int tagId = -1;
    private double tx, ty, ta;
    private long lastSeenMs;
    private String tagList = "-";

    @Override
    public void init() {
        Turret.SERVO_IS_CONTINUOUS = true;
        Turret.MIRROR_B = false;
        Turret.INVERT = false;
        Turret.ONLY = 0;

        try {
            limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
            limelight.pipelineSwitch(PIPELINE);
            limelight.setPollRateHz(20);          // above the frame rate the driver stalls
            limelight.start();
        } catch (Exception e) {
            limelight = null;
        }

        turret = Turret.find(hardwareMap);
        aim.reset();

        telemetry.addData("limelight", limelight == null ? "NOT in config" : "started");
        telemetry.addData("turret", turret == null ? "NOT FOUND" : turret.describe());
        telemetry.addData("hive tags", java.util.Arrays.toString(HIVE_TAGS));
        telemetry.update();
    }

    @Override
    public void loop() {
        if (gamepad1.aWasPressed()) aimEnabled = !aimEnabled;
        if (gamepad1.xWasPressed()) aim.reset();

        readTags();

        boolean fresh = haveTag && (System.currentTimeMillis() - lastSeenMs) < 150;
        double err = tx - AIM_OFFSET_DEG;

        double power = 0;
        if (turret != null) {
            if (gamepad1.dpad_left) power = aim.manual(-1);
            else if (gamepad1.dpad_right) power = aim.manual(1);
            else if (!aimEnabled) power = aim.stop();
            else power = aim.update(err, fresh);

            if (power != lastPower) {
                lastPower = power;
                turret.setPower(power);
            }
        }

        telemetry.addData("limelight", limelight == null ? "NOT in config"
                : limelight.isConnected() ? "ok, " + limelight.getTimeSinceLastUpdate() + " ms old"
                : "UNREACHABLE (no usb link)");
        telemetry.addData("tag id", haveTag ? tagId : -1);
        telemetry.addData("tags in view", tagList);
        telemetry.addData("tx deg", tx);
        telemetry.addData("aim error deg", err);
        telemetry.addData("power", power);
        telemetry.addData("state", aim.isSearching() ? "SEARCHING" : fresh ? "TRACKING" : "HOLD");
        telemetry.addData("servo A / B", turret == null ? "-"
                : String.format("%.3f / %.3f", turret.reported(), turret.reportedB()));
        telemetry.update();

        long now = System.currentTimeMillis();
        if (now - lastLogMs > 1000) {
            lastLogMs = now;
            Log.i("LLTURRET_TELEM", String.format(
                    "ll=%s tag=%d tags=%s tx=%.1f err=%.1f power=%.2f fresh=%s search=%s aim=%s",
                    limelight == null ? "noconfig" : limelight.isConnected() ? "ok" : "unreachable",
                    haveTag ? tagId : -1, tagList, tx, err, power, fresh, aim.isSearching(), aimEnabled));
        }
    }

    /** Picks the biggest hive tag; falls back to any tag so the bench test still shows something. */
    private void readTags() {
        if (limelight == null) return;
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) return;

        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (tags == null || tags.isEmpty()) {
            tagList = "none";
            haveTag = false;
            return;
        }

        StringBuilder ids = new StringBuilder();
        LLResultTypes.FiducialResult best = null;
        LLResultTypes.FiducialResult bestAny = null;
        for (LLResultTypes.FiducialResult t : tags) {
            if (ids.length() > 0) ids.append(',');
            ids.append(t.getFiducialId());
            if (bestAny == null || t.getTargetArea() > bestAny.getTargetArea()) bestAny = t;
            if (TARGET_TAG_ID != 0) {
                if (t.getFiducialId() == TARGET_TAG_ID) best = t;
                continue;
            }
            for (int id : HIVE_TAGS) {
                if (t.getFiducialId() == id && (best == null || t.getTargetArea() > best.getTargetArea())) best = t;
            }
        }
        tagList = ids.toString();
        if (best == null) best = bestAny;

        tx = best.getTargetXDegrees();
        ty = best.getTargetYDegrees();
        ta = best.getTargetArea();
        tagId = best.getFiducialId();
        lastSeenMs = System.currentTimeMillis();
        haveTag = true;
    }

    @Override
    public void stop() {
        if (turret != null) turret.stop();
        if (limelight != null) limelight.stop();
    }
}
