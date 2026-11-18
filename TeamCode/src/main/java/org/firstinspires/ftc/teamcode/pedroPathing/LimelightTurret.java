package org.firstinspires.ftc.teamcode.pedroPathing;

import android.util.Log;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.List;

/**
 * Limelight Turret — turret-only aim test, no drivetrain, no shooter.
 *
 * The Limelight connects straight to the Control Hub over USB, so this needs nothing but the
 * camera and the two turret servos. It finds the biggest AprilTag in view (or TARGET_TAG_ID if
 * you set one), and drives the turret until that tag sits on the aim point.
 *
 *   A = toggle auto-aim
 *   dpad left / right = manual override
 *   Y = flip turret direction (Turret.INVERT)
 *
 * Telemetry shows every tag id in view, so you can read off the hive's tag and then lock
 * TARGET_TAG_ID to it.
 */
@Configurable
@TeleOp(name = "Limelight Turret", group = "Vision")
public class LimelightTurret extends OpMode {

    public static String LIMELIGHT_NAME = "limelight";
    public static int PIPELINE = 1;                 // pipe_fiducial
    public static int TARGET_TAG_ID = 0;            // 0 = biggest tag wins
    public static double MAX_STALE_MS = 150;

    /** Camera-to-barrel angle: aim until tx equals this. 0 = camera parallel to the barrel. */
    public static double AIM_OFFSET_DEG = 0;

    public static double AIM_POWER_PER_DEG = 0.02;   // servo power per degree of error
    public static double AIM_MAX_POWER = 0.35;
    public static double AIM_TOLERANCE_DEG = 0.8;    // deadband
    public static double MANUAL_POWER = 0.18;

    private Limelight3A limelight;
    private Turret turret;

    private boolean autoAim = true;
    private double lastTurretPower = Double.NaN;
    private long lastLogMs;

    // last target
    private boolean haveTag;
    private int tagId = -1;
    private double tx, ty, ta;
    private long lastSeenMs;
    private String tagList = "-";

    @Override
    public void init() {
        try {
            limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
            limelight.pipelineSwitch(PIPELINE);
            limelight.setPollRateHz(50);       // must be before start()
            limelight.start();
        } catch (Exception e) {
            limelight = null;
        }

        turret = Turret.find(hardwareMap);

        telemetry.addData("limelight", limelight == null ? "NOT in config" : "started");
        telemetry.addData("turret", turret == null ? "NOT FOUND" : turret.describe());
        telemetry.addData("pipeline", PIPELINE);
        telemetry.update();
    }

    @Override
    public void loop() {
        if (gamepad1.aWasPressed()) autoAim = !autoAim;
        if (gamepad1.yWasPressed()) Turret.INVERT = !Turret.INVERT;

        readTarget();

        LLStatus st = limelight != null ? limelight.getStatus() : null;
        boolean reachable = st != null;
        boolean fresh = haveTag && (System.currentTimeMillis() - lastSeenMs) < MAX_STALE_MS;

        double aimError = tx - AIM_OFFSET_DEG;
        double turretPower = 0;

        if (turret != null) {
            if (gamepad1.dpad_left) {
                turretPower = -MANUAL_POWER;
            } else if (gamepad1.dpad_right) {
                turretPower = MANUAL_POWER;
            } else if (autoAim && fresh && Math.abs(aimError) > AIM_TOLERANCE_DEG) {
                turretPower = clamp(AIM_POWER_PER_DEG * aimError, -AIM_MAX_POWER, AIM_MAX_POWER);
            }
            if (turretPower != lastTurretPower) {
                lastTurretPower = turretPower;
                turret.setPower(turretPower);
            }
        }

        telemetry.addLine("---- CAMERA ----");
        telemetry.addData("limelight", limelight == null ? "NOT in config"
                : reachable ? "ok " + Math.round(st.getFps()) + " fps, pipe " + st.getPipelineIndex()
                : "UNREACHABLE (no usb link)");
        telemetry.addData("temp C", st != null ? st.getTemp() : 0);
        telemetry.addLine("---- TARGET ----");
        telemetry.addData("tag id", haveTag ? tagId : -1);
        telemetry.addData("tags in view", tagList);
        telemetry.addData("tx deg", tx);
        telemetry.addData("ty deg", ty);
        telemetry.addData("ta %", ta * 100);
        telemetry.addData("age ms", haveTag ? System.currentTimeMillis() - lastSeenMs : -1);
        telemetry.addLine("---- TURRET ----");
        telemetry.addData("auto aim", autoAim);
        telemetry.addData("aim error deg", aimError);
        telemetry.addData("power", turretPower);
        telemetry.addData("turret", turret == null ? "NOT FOUND" : turret.describe());
        telemetry.addData("servo A / B", turret == null ? "-"
                : String.format("%.3f / %.3f", turret.reported(), turret.reportedB()));
        telemetry.addData("INVERT (Y)", Turret.INVERT);
        telemetry.update();

        long now = System.currentTimeMillis();
        if (now - lastLogMs > 1000) {
            lastLogMs = now;
            Log.i("LLTURRET_TELEM", String.format(
                    "ll=%s tag=%d tags=%s tx=%.1f err=%.1f ta=%.3f power=%.2f fresh=%s aim=%s invert=%s",
                    limelight == null ? "noconfig" : reachable ? "ok" : "unreachable",
                    haveTag ? tagId : -1, tagList, tx, aimError, ta, turretPower, fresh, autoAim, Turret.INVERT));
        }
    }

    /** Picks the target tag and refreshes tx/ty/ta plus the list of visible ids. */
    private void readTarget() {
        if (limelight == null) return;
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) return;

        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (tags == null || tags.isEmpty()) {
            tagList = "none";
            return;
        }

        StringBuilder ids = new StringBuilder();
        LLResultTypes.FiducialResult best = null;
        for (LLResultTypes.FiducialResult t : tags) {
            if (ids.length() > 0) ids.append(',');
            ids.append(t.getFiducialId());
            if (TARGET_TAG_ID != 0 && t.getFiducialId() != TARGET_TAG_ID) continue;
            if (best == null || t.getTargetArea() > best.getTargetArea()) best = t;
        }
        tagList = ids.toString();

        if (best == null) return;
        tx = best.getTargetXDegrees();
        ty = best.getTargetYDegrees();
        ta = best.getTargetArea();
        tagId = best.getFiducialId();
        lastSeenMs = System.currentTimeMillis();
        haveTag = true;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    @Override
    public void stop() {
        if (turret != null) turret.stop();
        if (limelight != null) limelight.stop();
    }
}
