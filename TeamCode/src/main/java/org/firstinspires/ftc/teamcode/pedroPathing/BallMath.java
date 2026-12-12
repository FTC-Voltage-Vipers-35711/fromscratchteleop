package org.firstinspires.ftc.teamcode.pedroPathing;

/**
 * Pure ball-detection math, kept out of {@link BallCounter} so it can be checked
 * without a robot: {@code javac BallMath.java && java BallMath}.
 */
final class BallMath {
    private BallMath() {
    }

    /** 0..1 distance of this reading from the learned empty reading. */
    static double score(int r, int g, int b, int a,
                        double baseR, double baseG, double baseB, double baseA,
                        double colourGain, boolean useBrightness) {
        double sum = r + g + b;
        double bsum = baseR + baseG + baseB;
        double chroma = 0;
        if (sum > 30 && bsum > 30) {
            chroma = Math.max(
                    Math.max(Math.abs(r / sum - baseR / bsum),
                            Math.abs(g / sum - baseG / bsum)),
                    Math.abs(b / sum - baseB / bsum));
        }
        double bright = Math.abs(a - baseA) / 255.0;
        return Math.max(chroma * colourGain, useBrightness ? bright : 0);
    }

    /** one step of the slow baseline follow (exponential, dt safe). */
    static double follow(double base, double now, double dt, double tau) {
        double k = 1 - Math.exp(-dt / Math.max(tau, 0.05));
        return base + k * (now - base);
    }

    public static void main(String[] args) {
        // empty sensor, exactly at its baseline -> nothing
        check("no change", score(100, 100, 100, 100, 100, 100, 100, 100, 2, true) == 0);
        // 2x brighter overall, same colour mix: only brightness, no colour shift
        double s = score(200, 200, 200, 200, 100, 100, 100, 100, 2, true);
        check("grey brightening is brightness-only", Math.abs(s - 100 / 255.0) < 1e-9);
        // same brightness, colour turns purple: colour alone must catch it
        double p = score(160, 60, 160, 100, 100, 100, 100, 100, 2, true);
        check("purple swapped in", p > 0.12);
        // ball blocks the LED: alpha collapses, colour unchanged
        double d = score(100, 100, 100, 10, 100, 100, 100, 100, 2, true);
        check("dark ball", Math.abs(d - 90 / 255.0) < 1e-9);
        // a small wobble in every channel stays under the trigger
        check("noise", score(104, 97, 102, 108, 100, 100, 100, 100, 2, true) < 0.06);
        // baseline follows slowly and never overshoots
        double f = follow(100, 200, 0.02, 2.0);
        check("follow moves toward the reading", f > 100 && f < 200);
        check("follow does not overshoot", follow(100, 0, 0.02, 2.0) >= 0);
        System.out.println("BallMath OK");
    }

    private static void check(String name, boolean ok) {
        if (!ok) throw new AssertionError(name);
    }
}
