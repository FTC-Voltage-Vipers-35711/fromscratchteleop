package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.OpticalDistanceSensor;

import java.util.ArrayList;
import java.util.List;

/**
 * Raw look at whatever the active config says the colour sensors are.
 *
 * For each of color1 / color2 / color3 it prints the concrete device class the SDK
 * built and every proximity-ish number it will give up. Cover a sensor with a finger
 * or a ball: whichever line moves is the one to threshold on.
 *
 * It also lists every name in the config that answers as ColorSensor,
 * OpticalDistanceSensor or NormalizedColorSensor, so a mis-named or mis-typed
 * config entry shows up immediately instead of silently reading zero.
 */
@Disabled
@TeleOp(name = "I2C Sensor Test", group = "9 Diagnostics")
public class I2CSensorTest extends LinearOpMode {

    private static final String[] NAMES = {"color1", "color2", "color3"};

    @Override
    public void runOpMode() {
        List<String> cs = names(ColorSensor.class);
        List<String> ods = names(OpticalDistanceSensor.class);
        List<String> ncs = names(NormalizedColorSensor.class);

        telemetry.addLine("config names -> ColorSensor=" + cs);
        telemetry.addLine("OpticalDistanceSensor=" + ods);
        telemetry.addLine("NormalizedColorSensor=" + ncs);
        telemetry.addLine("");

        List<ColorSensor> colors = new ArrayList<>();
        List<OpticalDistanceSensor> lights = new ArrayList<>();
        List<NormalizedColorSensor> norms = new ArrayList<>();
        for (String n : NAMES) {
            colors.add(get(ColorSensor.class, n));
            lights.add(get(OpticalDistanceSensor.class, n));
            norms.add(get(NormalizedColorSensor.class, n));
        }

        // turn the LEDs on for every sensor we did find
        for (ColorSensor c : colors) {
            if (c != null) {
                try {
                    c.enableLed(true);
                } catch (Exception ignored) {
                }
            }
        }

        waitForStart();

        while (opModeIsActive()) {
            telemetry.addLine("--- cover a sensor, watch for a moving number ---");
            for (int i = 0; i < NAMES.length; i++) {
                telemetry.addLine(NAMES[i] + "  " + describe(colors.get(i), lights.get(i), norms.get(i)));
            }
            telemetry.addLine("");
            telemetry.addLine("pad1 A = re-enable LEDs");
            telemetry.update();

            if (gamepad1.a) {
                for (ColorSensor c : colors) {
                    if (c != null) c.enableLed(true);
                }
                sleep(200);
            }
            sleep(80);
        }
    }

    private String describe(ColorSensor c, OpticalDistanceSensor o, NormalizedColorSensor n) {
        StringBuilder b = new StringBuilder();
        HardwareDevice any = c != null ? c : (o != null ? o : n);
        if (any == null) return "NOT IN CONFIG";
        b.append(any.getClass().getSimpleName()).append("  ");

        if (c != null) {
            try {
                b.append("a=").append(c.alpha())
                        .append(" r=").append(c.red())
                        .append(" g=").append(c.green())
                        .append(" b=").append(c.blue()).append("  ");
            } catch (Exception e) {
                b.append("color read threw  ");
            }
        }
        if (o != null) {
            try {
                b.append("light=").append(fmt(o.getLightDetected()))
                        .append(" raw=").append((int) o.getRawLightDetected())
                        .append("/").append((int) o.getRawLightDetectedMax()).append("  ");
            } catch (Exception e) {
                b.append("light read threw  ");
            }
        }
        if (n != null) {
            try {
                NormalizedRGBA rgba = n.getNormalizedColors();
                b.append("nA=").append(fmt(rgba.alpha));
            } catch (Exception e) {
                b.append("norm read threw");
            }
        }
        return b.toString();
    }

    private String fmt(double v) {
        return String.format("%.3f", v);
    }

    private <T> T get(Class<? extends T> cls, String name) {
        try {
            return hardwareMap.get(cls, name);
        } catch (Exception e) {
            return null;
        }
    }

    private List<String> names(Class<? extends HardwareDevice> cls) {
        try {
            return new ArrayList<>(hardwareMap.getAllNames(cls));
        } catch (Exception e) {
            return new ArrayList<>();
        }
    }
}
