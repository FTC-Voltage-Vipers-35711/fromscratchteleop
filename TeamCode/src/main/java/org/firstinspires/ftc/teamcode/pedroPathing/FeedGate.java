package org.firstinspires.ftc.teamcode.pedroPathing;

/**
 * The one feeder gate, shared by the match TeleOp and Shot Bench so a bench number is a match
 * number. A single threshold is not usable on a real flywheel:
 *
 *   - the wheel rings roughly +-100 rpm around its target, so a plain band test strobes the feeder
 *     at loop rate (2026-11-29: four "discs" logged in 130 ms while nothing moved);
 *   - a disc costs ~230 rpm with the four weight wheel, which is more than the accept band, so a
 *     plain test also shuts the feeder after every disc and the burst waits for recovery.
 *
 * So: open only when the wheel is in band AND not still climbing, then stay open until the wheel
 * makes a real excursion past `band + HYST`. READY_HOLD_MS is applied to the opening only, so the
 * hold is not paid again per disc.
 */
public final class FeedGate {

    private boolean open;
    private long openSinceMs;

    public void reset() {
        open = false;
        openSinceMs = 0;
    }

    public boolean isOpen() {
        return open;
    }

    /**
     * @param rpm     measured wheel speed
     * @param target  latched shot speed
     * @param rateRpmS filtered acceleration, rpm/s (positive = still climbing)
     * @param nowMs   wall clock
     * @return true when the feeder may run
     */
    public boolean update(double rpm, double target, double rateRpmS, long nowMs) {
        if (target <= 0) {
            open = false;
            return false;
        }
        double low = -CompetitionTeleOp.SHOT_READY_RPM;
        double high = CompetitionTeleOp.FEED_ONE_SIDED
                ? CompetitionTeleOp.SHOT_READY_OVER_RPM : CompetitionTeleOp.SHOT_READY_RPM;
        double err = rpm - target;

        if (open) {
            double hyst = CompetitionTeleOp.FEED_GATE_HYST_RPM;
            if (err < low - hyst || err > high + hyst) open = false;
        } else if (err >= low && err <= high && rateRpmS <= CompetitionTeleOp.FEED_MAX_RISE_RPM_S) {
            // In band is not enough: while the wheel sweeps up through the band a disc leaves at
            // whatever speed it had, which is the classic first-shot-goes-long.
            open = true;
            openSinceMs = nowMs;
        }

        if (!open) return false;
        return nowMs - openSinceMs >= CompetitionTeleOp.READY_HOLD_MS;
    }
}
