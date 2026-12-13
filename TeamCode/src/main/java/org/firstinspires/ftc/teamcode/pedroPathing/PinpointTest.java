package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

/**
 * Pinpoint cable / comms test. Nothing is commanded: it only reads the odometry computer and says
 * whether the I2C transaction succeeded.
 *
 * Use it to tell a bad cable from a bad device: run it and gently flex/seat the 4-pin cable at both
 * ends. If OK/FAIL flips while you wiggle, it is the cable or the connector. If it never succeeds,
 * the device (or its firmware) is the problem.
 *
 *   A = reset position (only meaningful if reads are succeeding)
 *
 * logcat: PINPOINT_READ once a second, plus PINPOINT_EVENT on every state change.
 */
@Disabled
@TeleOp(name = "Pinpoint Test", group = "9 Diagnostics")
public class PinpointTest extends OpMode {

    public static String DEVICE_NAME = "pc";

    private GoBildaPinpointDriver pinpoint;
    private long loops, readsOk, readsFailed;
    private boolean lastOk;
    private long lastLogMs;
    private String error = "";

    @Override
    public void init() {
        try {
            pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, DEVICE_NAME);
        } catch (Exception e) {
            pinpoint = null;
            error = e.getClass().getSimpleName() + ": " + e.getMessage();
        }
        android.util.Log.i("PINPOINT_EVENT", "init device=" +
                (pinpoint == null ? "MISSING " + error : "found"));
        telemetry.addData("pinpoint", pinpoint == null ? "NOT IN CONFIG (" + error + ")" : "found");
        telemetry.update();
    }

    @Override
    public void loop() {
        loops++;
        boolean ok = false;
        double x = 0, y = 0, h = 0;
        String why = "";

        if (pinpoint != null) {
            try {
                pinpoint.update();
                x = pinpoint.getPosX(DistanceUnit.INCH);
                y = pinpoint.getPosY(DistanceUnit.INCH);
                h = pinpoint.getHeading(AngleUnit.DEGREES);
                ok = true;
            } catch (Exception e) {
                why = e.getClass().getSimpleName();
            }
        } else {
            why = "no device";
        }

        if (ok) readsOk++; else readsFailed++;

        if (ok != lastOk) {
            lastOk = ok;
            android.util.Log.i("PINPOINT_EVENT", String.format("%s after %d ok / %d failed (%s)",
                    ok ? "READS OK  " : "READS FAIL", readsOk, readsFailed, why));
        }

        if (gamepad1.aWasPressed() && pinpoint != null) {
            try { pinpoint.resetPosAndIMU(); } catch (Exception ignored) { }
        }

        telemetry.addData("reads ok", readsOk);
        telemetry.addData("reads failed", readsFailed);
        telemetry.addData("state", ok ? "OK" : "FAIL " + why);
        telemetry.addData("pos x / y", "%.2f / %.2f in", x, y);
        telemetry.addData("heading", "%.1f deg", h);
        telemetry.addData("loops", loops);
        telemetry.addLine("flex the 4-pin cable at both ends while watching OK/FAIL");
        telemetry.update();

        long nowMs = System.currentTimeMillis();
        if (nowMs - lastLogMs > 1000) {
            lastLogMs = nowMs;
            android.util.Log.i("PINPOINT_READ", String.format(
                    "ok=%s x=%.2f y=%.2f h=%.1f okCount=%d failCount=%d err=%s",
                    ok, x, y, h, readsOk, readsFailed, why));
        }
    }
}
