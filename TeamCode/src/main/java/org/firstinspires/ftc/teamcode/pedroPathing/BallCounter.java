package org.firstinspires.ftc.teamcode.pedroPathing;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Counts balls in the transport by CHANGE, never by an absolute number.
 *
 * The three REV Color Sensor V2/V3 units read differently from one field to the
 * next and drift while the robot runs (pack sag changes the LED, ambient light
 * changes, the tube is never perfectly clean). A fixed "alpha > 0.35" test
 * therefore works on the bench and lies in a match. Instead every sensor learns
 * its own empty reading (a baseline) and a ball is whatever moves away from it.
 *
 * Per sensor, every loop:
 *   colour  = how far the r:g:b mix moved from the baseline (scale free, so a
 *             brightness shift moves all three together and scores ~0)
 *   bright  = how far the clear channel moved from its baseline
 *   score   = max(colour * COLOUR_GAIN, bright)
 *
 * 0.00 means "sitting on the baseline, nothing there". A ball is scored by a
 * change that HOLDS: score above ON_DELTA for DEBOUNCE_MS (250 ms by default)
 * counts, and it only releases after score has been below OFF_DELTA for
 * RELEASE_MS. Short flicks of the number are noise; a number that moves and
 * stays moved is a ball.
 *
 * The baseline follows the empty sensor slowly (BASELINE_TAU_S) and freezes the
 * moment a ball is present, so a ball cannot teach the sensor to ignore it.
 * relearn() wipes the baselines and re-seeds them from the current readings -
 * use it with an empty tube, or in init.
 *
 * Sensors are in the order a ball meets them:
 *   color1 = I2C 1, outermost, sees a ball first
 *   color2 = I2C 2, middle of the transport
 *   color3 = I2C 3, top, just before the turret
 *
 * The count is how many sensors report a ball at once. It goes up the moment a
 * sensor confirms and comes back down CLEAR_MS after the sensors agree there
 * are fewer, so pulling the balls out empties the count without flicker.
 * reset() clears it immediately when balls leave by firing or dumping.
 */
@Configurable
public class BallCounter {
    /** score (0..1) above which a sensor starts counting a ball */
    public static double ON_DELTA = 0.05;
    /** score below which the ball is considered gone */
    public static double OFF_DELTA = 0.02;
    /** seconds the empty baseline takes to follow drift */
    public static double BASELINE_TAU_S = 2.0;
    /** score must stay above ON_DELTA this long before it counts */
    public static int DEBOUNCE_MS = 250;
    /** and must stay below OFF_DELTA this long before the ball is gone */
    public static int RELEASE_MS = 150;
    /** a lower count must hold this long before the total drops */
    public static int CLEAR_MS = 600;
    /** weight on the colour mix; brightness is 1:1 */
    public static double COLOUR_GAIN = 2.0;
    /** include the clear channel in the score */
    public static boolean USE_BRIGHTNESS = true;

    private final ColorSensor[] cs = new ColorSensor[3];

    private final double[] baseR = new double[3];
    private final double[] baseG = new double[3];
    private final double[] baseB = new double[3];
    private final double[] baseA = new double[3];

    private final int[] rawR = new int[3];
    private final int[] rawG = new int[3];
    private final int[] rawB = new int[3];
    private final int[] rawA = new int[3];
    private final double[] score = new double[3];

    private final long[] onSince = new long[3];
    private final long[] offSince = new long[3];
    private final boolean[] stable = new boolean[3];

    private int latched = 0;
    private int live = 0;
    private long lowSince = 0;

    private boolean primed = false;
    private long lastNano = 0;

    public BallCounter(HardwareMap map) {
        String[] names = {"color1", "color2", "color3"};
        for (int i = 0; i < 3; i++) {
            cs[i] = get(map, ColorSensor.class, names[i]);
            if (cs[i] != null) {
                try {
                    cs[i].enableLed(true);
                } catch (Exception ignored) {
                }
            }
        }
    }

    private <T> T get(HardwareMap map, Class<? extends T> cls, String name) {
        try {
            return map.get(cls, name);
        } catch (Exception e) {
            return null;
        }
    }

    public boolean present() {
        return cs[0] != null && cs[1] != null && cs[2] != null;
    }

    /** call once per loop */
    public void update() {
        double dt = dt();

        for (int i = 0; i < 3; i++) {
            ColorSensor c = cs[i];
            if (c == null) {
                score[i] = 0;
                stable[i] = false;
                continue;
            }
            // ONE I2C read per sensor per loop: argb() packs a,r,g,b. Calling
            // red()/green()/blue()/alpha() separately is four round trips each,
            // and that is what made the numbers crawl.
            int argb = c.argb();
            int a = (argb >> 24) & 0xFF;
            int r = (argb >> 16) & 0xFF;
            int g = (argb >> 8) & 0xFF;
            int b = argb & 0xFF;
            rawR[i] = r;
            rawG[i] = g;
            rawB[i] = b;
            rawA[i] = a;

            if (!primed) {
                seed(i);
            }

            score[i] = BallMath.score(r, g, b, a,
                    baseR[i], baseG[i], baseB[i], baseA[i], COLOUR_GAIN, USE_BRIGHTNESS);

            boolean above = stable[i] ? score[i] >= OFF_DELTA : score[i] >= ON_DELTA;
            long now = System.currentTimeMillis();
            if (above) {
                offSince[i] = 0;
                if (onSince[i] == 0) onSince[i] = now;
                if (now - onSince[i] >= DEBOUNCE_MS) stable[i] = true;
            } else {
                onSince[i] = 0;
                if (offSince[i] == 0) offSince[i] = now;
                if (now - offSince[i] >= RELEASE_MS) stable[i] = false;
            }

            // learn the empty reading only while nothing is detected; a score
            // between OFF and ON is slowed down so a marginal ball is not absorbed
            if (!stable[i]) {
                double tau = score[i] < OFF_DELTA ? BASELINE_TAU_S : BASELINE_TAU_S * 4;
                baseR[i] = BallMath.follow(baseR[i], r, dt, tau);
                baseG[i] = BallMath.follow(baseG[i], g, dt, tau);
                baseB[i] = BallMath.follow(baseB[i], b, dt, tau);
                baseA[i] = BallMath.follow(baseA[i], a, dt, tau);
            }
        }
        primed = true;

        live = 0;
        for (int i = 0; i < 3; i++) {
            if (stable[i]) live++;
        }

        // count rises immediately, but falls only after the drop has held, so a
        // ball rolling between sensors does not flicker the number and a real
        // removal still clears it
        long now = System.currentTimeMillis();
        if (live >= latched) {
            latched = live;
            lowSince = 0;
        } else if (lowSince == 0) {
            lowSince = now;
        } else if (now - lowSince >= CLEAR_MS) {
            latched = live;
            lowSince = 0;
        }
    }

    private void seed(int i) {
        int argb = cs[i].argb();
        baseA[i] = (argb >> 24) & 0xFF;
        baseR[i] = (argb >> 16) & 0xFF;
        baseG[i] = (argb >> 8) & 0xFF;
        baseB[i] = argb & 0xFF;
    }

    public int balls() {
        return latched;
    }

    public int live() {
        return live;
    }

    public boolean full() {
        return latched >= 3;
    }

    public boolean sees(int index) {
        return index >= 0 && index < 3 && stable[index];
    }

    /** the value the decision was made on: max(colour change * gain, brightness change) */
    public double level(int index) {
        return index >= 0 && index < 3 ? score[index] : 0;
    }

    /** learned empty-readings, for telemetry */
    public double base(int index) {
        return index >= 0 && index < 3 ? baseA[index] / 255.0 : 0;
    }

    public double alpha(int index) {
        return index >= 0 && index < 3 ? rawA[index] / 255.0 : 0;
    }

    public int red(int index) {
        return index >= 0 && index < 3 ? rawR[index] : 0;
    }

    public int green(int index) {
        return index >= 0 && index < 3 ? rawG[index] : 0;
    }

    public int blue(int index) {
        return index >= 0 && index < 3 ? rawB[index] : 0;
    }

    /** call when balls leave the robot (fire or dump) */
    public void reset() {
        latched = 0;
        live = 0;
        lowSince = 0;
        for (int i = 0; i < 3; i++) {
            stable[i] = false;
            onSince[i] = 0;
            offSince[i] = 0;
        }
    }

    /** with an empty tube: forget the old baseline and learn the current reading */
    public void relearn() {
        primed = false;
        latched = 0;
        for (int i = 0; i < 3; i++) {
            stable[i] = false;
            onSince[i] = 0;
            offSince[i] = 0;
        }
    }

    private double dt() {
        long now = System.nanoTime();
        if (lastNano == 0) {
            lastNano = now;
            return 0.02;
        }
        double d = (now - lastNano) / 1e9;
        lastNano = now;
        return Math.min(d, 0.1);
    }
}
