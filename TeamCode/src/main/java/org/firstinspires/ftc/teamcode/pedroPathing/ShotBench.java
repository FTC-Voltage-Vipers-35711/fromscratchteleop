package org.firstinspires.ftc.teamcode.pedroPathing;

import android.util.Log;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * Shot Bench — one button measures the whole shot cycle, so "it takes forever" becomes numbers.
 *
 * The flywheel now has four weights on it, which changes three things: it spins up slower, a disc
 * barely dents its speed, and it takes longer to recover from a real dip. All three are exactly
 * what this OpMode measures, with the SAME control law the match TeleOp uses (feed-forward +
 * RPM_P_GAIN + RPM_I_GAIN + the spin-up boost), so the numbers transfer without a rebuild.
 *
 *   A ......... run the sequence: spin up from rest, then feed continuously, then report
 *   B ......... abort / stop
 *   X ......... spin-up boost on/off (run A twice to see what the boost is actually worth)
 *   Y ......... bench rpm = table value for the measured range / last value
 *   dpad up ... bench rpm +100        dpad down ... bench rpm -100
 *   right trigger (hold) ... manual spin at the bench rpm
 *   left trigger (hold) .... manual feed
 *
 * Nothing needs a tag: the bench spins a fixed rpm (default = the 48 in table row). With 4 weights
 * the top speed does not change, only how fast it gets there, so a fixed rpm measures the wheel.
 *
 * Everything is reported as one log line per event plus a trace, read from the laptop:
 *   adb logcat -s BENCH BENCH_TRACE
 */
@Configurable
@Disabled
@TeleOp(name = "Shot Bench", group = "9 Diagnostics")
public class ShotBench extends OpMode {

    /** Where the automated run spins to. 2679 = the measured 48 in row. */
    public static double BENCH_RPM = 2679;
    public static double RPM_STEP = 100;

    /** The bench runs the teleop's boost switch, so one flag tests both laws. */
    public static boolean BOOST = CompetitionTeleOp.SPINUP_BOOST;

    /** How long the automated run keeps feeding once the wheel is on speed, ms. */
    public static long BURST_MS = 8000;
    /** One disc affects the wheel more than this many rpm below the on-speed baseline. */
    public static double DIP_RPM = 150;   // above the wheel's own +-100 rpm ring
    /** Feeding needs the wheel at or above this many rpm under the target (one-sided, as in teleop). */
    public static double GATE_LOW_RPM = CompetitionTeleOp.SHOT_READY_RPM;

    /**
     * There is NO encoder on the feeder motor, so it must run in power mode. RUN_USING_ENCODER
     * without an encoder is how a REV motor ends up "commanded but silent". Y flips it for testing.
     */
    public static boolean FEEDER_ENCODER_MODE = false;
    public static double FEED_POWER = 1.0;
    public static double REVERSE_FEED_POWER = -0.6;

    /** Ring buffer long enough for a 40 s run at 50 Hz. */
    private static final int TRACE_MAX = 2048;

    private DcMotor shooterA, shooterB, intake;
    private final double[] tRpm = new double[TRACE_MAX];
    private final long[] tMs = new long[TRACE_MAX];
    private int traceCount;

    private int phase;                     // 0 idle, 1 spin-up, 2 burst, 3 done
    private long phaseStartMs, spinupMs, burstStartMs;
    private boolean boosting;
    private int gateCloses;
    private boolean gateWasOpen;
    private double batteryVoltage = 12.5;
    private long lastLogMs;
    private String summary = "-";
    private double intakePowerCmd;
    /** Compact per-sample log: t_s:rpm:cmd%:feed%:amps - so a whole run is readable afterwards. */
    private final StringBuilder sBuf = new StringBuilder();
    private long sLastMs;

    @Override
    public void init() {
        attachShooters();
        attachIntake();
        telemetry.addData("shooter", (shooterA == null ? "none" : shooterA.getDeviceName())
                + " / " + (shooterB == null ? "none" : shooterB.getDeviceName()));
        telemetry.addData("feeder", intake == null ? "NOT FOUND" : intake.getDeviceName());
        telemetry.addData("bench rpm", "%.0f", BENCH_RPM);
        telemetry.update();
    }

    @Override
    public void start() {
        traceCount = 0;
        phase = 0;
        summary = "-";
    }

    @Override
    public void loop() {
        long nowMs = System.currentTimeMillis();
        readBattery();

        if (gamepad1.xWasPressed()) BOOST = !BOOST;
        if (gamepad1.yWasPressed()) {
            FEEDER_ENCODER_MODE = !FEEDER_ENCODER_MODE;
            if (intake != null) {
                intake.setMode(FEEDER_ENCODER_MODE ? DcMotor.RunMode.RUN_USING_ENCODER
                        : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }
            Log.i("BENCH", "feeder mode -> " + (FEEDER_ENCODER_MODE ? "USING encoder" : "WITHOUT encoder"));
        }
        if (gamepad1.dpad_up) BENCH_RPM = Math.min(CompetitionTeleOp.SHOOTER_MAX_RPM, BENCH_RPM + RPM_STEP);
        if (gamepad1.dpad_down) BENCH_RPM = Math.max(500, BENCH_RPM - RPM_STEP);

        if (gamepad1.bWasPressed()) {
            finish("aborted by B");
            return;
        }
        if (gamepad1.aWasPressed() && phase == 0) {
            sBuf.setLength(0);
            sLastMs = 0;
            traceCount = 0;
            integral = 0;          // every run starts from the same state
            rpmRate = 0;
            gate.reset();
            phase = 1;
            phaseStartMs = nowMs;
            Log.i("BENCH", String.format("START rpm=%.0f boost=%s burst=%.1f s V=%.1f "
                            + "feeder_encoder=%s feeder_amps=%.2f",
                    BENCH_RPM, BOOST, BURST_MS / 1000.0, batteryVoltage,
                    FEEDER_ENCODER_MODE, intakeCurrentA()));
        }

        double rpm = wheelRpm();
        boolean inBand = rpm >= BENCH_RPM - GATE_LOW_RPM && rpm <= BENCH_RPM + CompetitionTeleOp.SHOT_READY_OVER_RPM;

        // ---- automated phases ----
        double cmdRpm = 0;
        double feed = 0;
        if (phase == 1) {
            cmdRpm = BENCH_RPM;
            if (inBand) {
                spinupMs = nowMs - phaseStartMs;
                Log.i("BENCH", String.format("SPINUP %.0f ms  boost=%s  rpm=%.0f target=%.0f V=%.1f",
                        (double) spinupMs, BOOST, rpm, BENCH_RPM, batteryVoltage));
                phase = 2;
                burstStartMs = nowMs;
                gateCloses = 0;
                gateWasOpen = true;
            }
        } else if (phase == 2) {
            cmdRpm = BENCH_RPM;
            feed = gate.update(rpm, BENCH_RPM, rpmRate, nowMs) ? FEED_POWER : 0;   // the real gate
            if (!inBand && gateWasOpen) gateCloses++;   // feeder shut this many times
            gateWasOpen = inBand;
            if (nowMs - burstStartMs >= BURST_MS) finish("burst complete");
        }

        // ---- manual ----
        if (phase == 0) {
            if (gamepad1.right_trigger > 0.15) cmdRpm = BENCH_RPM;
            if (gamepad1.left_trigger > 0.15) feed = FEED_POWER;
        }

        setWheel(cmdRpm);
        if (intake != null) intake.setPower(feed);
        intakePowerCmd = feed;

        // ---- trace ----
        if (phase == 1 || phase == 2) {
            if (traceCount < TRACE_MAX) {
                tRpm[traceCount] = rpm;
                tMs[traceCount] = nowMs;
                traceCount++;
            }
        }

        telemetry.addData("phase", phase == 0 ? "idle (A to run)" : phase == 1 ? "SPIN-UP"
                : phase == 2 ? String.format("BURST %.1f / %.1f s",
                (nowMs - burstStartMs) / 1000.0, BURST_MS / 1000.0) : "done");
        telemetry.addData("rpm", "%.0f / %.0f%s", rpm, BENCH_RPM,
                inBand ? "   IN BAND" : (rpm < BENCH_RPM ? "   below" : "   ABOVE"));
        telemetry.addData("boost / gate", "%s / %d gate closes", BOOST ? "ON" : "OFF", gateCloses);
        telemetry.addData("feeder", "cmd %.2f   %.2f A%s", intakePowerCmd, intakeCurrentA(),
                (intake != null && Math.abs(intakePowerCmd) > 0.5 && intakeCurrentA() < 0.15)
                        ? "   NO CURRENT - not powered" : "");
        telemetry.addData("battery V", "%.1f", batteryVoltage);
        telemetry.addData("last run", summary);
        telemetry.addLine("A=run  B=stop  X=boost  Y=feeder mode  dpad=rpm  RT=spin  LT=feed");
        telemetry.update();

        if (phase == 1 || phase == 2) {
            sBuf.append(String.format("%.2f:%.0f:%.0f:%.0f:%.2f ",
                    (nowMs - phaseStartMs) / 1000.0, rpm, appliedPower * 100, feed * 100, intakeCurrentA()));
            if (nowMs - sLastMs > 500) {
                sLastMs = nowMs;
                Log.i("BENCH_S", sBuf.toString());
                Log.i("BENCH_PID", String.format(
                        "t=%.2f rpm=%.0f target=%.0f V=%.1f ff=%.3f err=%.0f int=%.0f I=%.3f D=%.3f rate=%.0f cmd=%.3f applied=%.3f",
                        (nowMs - phaseStartMs) / 1000.0, rpm, BENCH_RPM, batteryVoltage, ffLast, errLast,
                        integral, CompetitionTeleOp.RPM_I_GAIN * integral,
                        -CompetitionTeleOp.RPM_D_GAIN * rpmRate, rpmRate, cmdLast, appliedPower));
                sBuf.setLength(0);
            }
        }
    }

    /** Stops everything, then reports what the run measured. */
    private void finish(String why) {
        setWheel(0);
        if (intake != null) intake.setPower(0);
        phase = 3;
        analyse(why);
        // Re-arm so a second A press runs again.
        phase = 0;
    }

    /**
     * Turns the trace into the three numbers that decide match behaviour:
     * spin-up time, droop per disc, and the interval between discs.
     *
     * A disc shows up as a dip below the on-speed baseline. Depth = how much speed the disc stole,
     * width = how long the wheel was off speed (that is time the feeder is shut), spacing = the
     * real shot interval.
     */
    private void analyse(String why) {
        if (traceCount < 5) { summary = "no trace data"; Log.i("BENCH", "NO TRACE"); return; }

        // Baseline: average of the samples right before the burst started (wheel on speed).
        int burstIdx = traceCount;
        for (int i = 1; i < traceCount; i++) {
            if (tMs[i] - phaseStartMs >= spinupMs) { burstIdx = i; break; }
        }
        // On-speed baseline: median of the burst, which ignores both the spin-up ramp and dips.
        double[] post = new double[traceCount - burstIdx];
        for (int i = burstIdx; i < traceCount; i++) post[i - burstIdx] = tRpm[i];
        java.util.Arrays.sort(post);
        double baseSum = post.length == 0 ? BENCH_RPM : post[post.length / 2];
        int baseCount = 1;
        double baseline = baseCount == 0 ? BENCH_RPM : baseSum / baseCount;
        double peak = baseline;
        for (int i = burstIdx; i < traceCount; i++) peak = Math.max(peak, tRpm[i]);

        double lowest = baseline;
        for (int i = burstIdx; i < traceCount; i++) lowest = Math.min(lowest, tRpm[i]);
        int dips = 0;
        double worstDepth = 0, sumGap = 0, lastDipMs = 0, firstDipMs = 0;
        boolean inDip = false;
        long dipStart = 0;
        double dipMin = baseline;
        double worstWidth = 0;
        for (int i = burstIdx; i < traceCount; i++) {
            double r = tRpm[i];
            if (!inDip && r < baseline - DIP_RPM) {
                inDip = true;
                dipStart = tMs[i];
                dipMin = r;
            } else if (inDip) {
                dipMin = Math.min(dipMin, r);
                if (r > baseline - DIP_RPM * 0.5) {
                    inDip = false;
                    dips++;
                    worstDepth = Math.max(worstDepth, baseline - dipMin);
                    worstWidth = Math.max(worstWidth, (double) (tMs[i] - dipStart));
                    if (dips == 1) firstDipMs = dipStart;
                    else sumGap += dipStart - lastDipMs;
                    lastDipMs = dipStart;
                }
            }
        }

        double avgGap = dips > 1 ? sumGap / (dips - 1) : 0;
        summary = String.format("spinup %.0f ms | peak %.0f (target %.0f) | %d dips | droop %.0f rpm | off %.0f ms | gap %.0f ms",
                (double) spinupMs, peak, BENCH_RPM, dips, worstDepth, worstWidth, avgGap);
        Log.i("BENCH", String.format(
                "RESULT %s: spinup=%.0f ms boost=%s baseline=%.0f peak=%.0f dip_rpm=%.0f discs=%d worst_droop=%.0f "
                        + "worst_off_speed=%.0f ms avg_gap=%.0f ms (~%.2f discs/s) min=%.0f target=%.0f V=%.1f",
                why, (double) spinupMs, BOOST, baseline, peak, DIP_RPM, dips, worstDepth, worstWidth,
                avgGap, avgGap > 0 ? 1000.0 / avgGap : 0, lowest, BENCH_RPM, batteryVoltage));

        // Raw trace in chunks of 50: 2 columns per sample so one line stays short.
        for (int i = 0; i < traceCount; i += 50) {
            StringBuilder sb = new StringBuilder("TRACE ");
            for (int j = i; j < Math.min(i + 50, traceCount); j++) {
                sb.append(String.format("%.0f ", tRpm[j]));
            }
            Log.i("BENCH_TRACE", sb.toString());
        }
        traceCount = 0;
    }

    /** The TeleOp's law, unchanged: boost to full power, then feed-forward + PI on rpm error. */
    private void setWheel(double rpm) {
        if (rpm <= 0) {
            boosting = false;
            apply(0);
            return;
        }
        double measured = wheelRpm();
        double err = rpm - measured;
        double dtSeconds = lastMeasuredNs == 0 ? 0.02
                : Math.min((System.nanoTime() - lastMeasuredNs) / 1e9, 0.1);
        if (BOOST && err > CompetitionTeleOp.SPINUP_BOOST_RPM) {
            boosting = true;
            cmdLast = 1.0;
            errLast = err;
            ffLast = clamp(rpm / CompetitionTeleOp.SHOOTER_RPM_AT_FULL_POWER, 0, 1);
            apply(1.0);
            return;
        }
        boosting = false;
        double rawRate = lastMeasuredNs == 0 ? 0 : (measured - lastMeasured) / dtSeconds;
        rpmRate = rpmRate * 0.9 + clamp(rawRate, -4000, 4000) * 0.1;
        lastMeasured = measured;
        lastMeasuredNs = System.nanoTime();
        double ff = clamp(rpm / CompetitionTeleOp.SHOOTER_RPM_AT_FULL_POWER, 0, 1);
        double cmd = clamp(ff + CompetitionTeleOp.RPM_P_GAIN * err
                + CompetitionTeleOp.RPM_I_GAIN * integral
                - CompetitionTeleOp.RPM_D_GAIN * rpmRate, 0, 1);
        ffLast = ff;
        errLast = err;
        cmdLast = cmd;
        integral = clamp(integral + err * 0.02, -CompetitionTeleOp.RPM_INTEGRAL_MAX,
                CompetitionTeleOp.RPM_INTEGRAL_MAX);
        apply(cmd);
    }

    private double integral, rpmRate, lastMeasured;
    private double ffLast, errLast, cmdLast, appliedPower;
    private final FeedGate gate = new FeedGate();
    private long lastMeasuredNs;

    /** Bench writes raw power: no voltage scale, so a run measures the wheel, not the pack. */
    private void apply(double power) {
        appliedPower = power;
        double p = LimelightAim.SHOOTER_INVERT ? -power : power;
        if (shooterA != null) shooterA.setPower(p);
        if (shooterB != null) shooterB.setPower(LimelightAim.SHOOTER_B_REVERSED ? -p : p);
    }

    /** Feeder current. No encoder on this motor, so current is the only "is it powered" signal. */
    private double intakeCurrentA() {
        if (intake instanceof DcMotorEx) {
            try {
                return ((DcMotorEx) intake).getCurrent(CurrentUnit.AMPS);
            } catch (Exception ignored) { }
        }
        return 0;
    }

    private double wheelRpm() {        DcMotor enc = shooterB != null ? shooterB : shooterA;   // B carries the encoder
        if (!(enc instanceof DcMotorEx)) return 0;
        return Math.abs(((DcMotorEx) enc).getVelocity()) * 60.0 / CompetitionTeleOp.SHOOTER_MOTOR_CPR
                * CompetitionTeleOp.SHOOTER_WHEEL_PER_MOTOR;
    }

    private void readBattery() {
        try {
            if (hardwareMap.voltageSensor != null && hardwareMap.voltageSensor.iterator().hasNext()) {
                batteryVoltage = hardwareMap.voltageSensor.iterator().next().getVoltage();
            }
        } catch (Exception ignored) { }
    }

    private void attachShooters() {
        java.util.TreeSet<String> names = new java.util.TreeSet<>();
        for (String name : hardwareMap.getAllNames(DcMotor.class)) {
            if (name.toLowerCase().contains("shoot")) names.add(name);
        }
        for (String name : names) {
            DcMotor m;
            try { m = hardwareMap.get(DcMotor.class, name); } catch (Exception e) { continue; }
            if (m == null) continue;
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            if (shooterA == null) shooterA = m;
            else if (shooterB == null) { shooterB = m; break; }
        }
    }

    private void attachIntake() {
        for (String name : hardwareMap.getAllNames(DcMotor.class)) {
            if (name.toLowerCase().contains("intake")) {
                try { intake = hardwareMap.get(DcMotor.class, name); } catch (Exception ignored) { }
                if (intake != null) {
            intake.setMode(FEEDER_ENCODER_MODE ? DcMotor.RunMode.RUN_USING_ENCODER
                    : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
                break;
            }
        }
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    @Override
    public void stop() {
        setWheel(0);
        if (intake != null) intake.setPower(0);
    }
}
