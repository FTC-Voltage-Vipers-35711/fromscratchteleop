# Agent notes — Voltage Vipers 35711 robot

Last updated 2026-11-18. Written for whoever (human or agent) picks this up next.

Everything below was learned on the actual robot, not from docs. Read the "Known wrong" section
before trusting any number.

---

## 1. Hardware facts that are not obvious

- **Drive motor names do not match their corners.** `front_left_motor` is front-left, but
  `front_right_motor` is BACK-left, `back_left_motor` is FRONT-right, `back_right_motor` is
  back-right. Verified with `Motor Direction Test`. Pedro slots point at the real corners.
- **The turret is two Axon MAX MK2 servos driving one shaft, configured as `Servo` in the Driver
  Station but physically CONTINUOUS rotation.** `0.5` = stop, `0.0` and `1.0` = full speed.
  There is no turret encoder and there never will be, so turret angle is dead-reckoned.
- **The flywheel encoder reads zero.** `DcMotorEx.getVelocity()` returns 0 no matter what,
  which means `setVelocity()` PID saturates: any RPM request becomes 100 % power. This is why
  the first real shot flew far over the goal. Everything shooting-related is therefore
  **power-based**, never RPM-based.
- **Two flywheel motors** (Expansion Hub ports 1 and 2) spin opposite each other. They were
  wired so that equal electrical commands counter-rotate on the wheels, hence
  `SHOOTER_B_REVERSED = false`.
- **The Limelight is USB-powered from the Control Hub.** A stalled pair of turret servos sags
  the 5 V rail and the camera drops off the bus (`fresh=false` in the logs for seconds). Turret
  power is capped at 0.15 for this reason.
- **Configs on the hub** live as XML in `/sdcard/FIRST/`. The active one is
  `simpleMechanamDrive.xml`. Motor names in it have been renamed twice already
  (`turretShooter1/2` → `turretShootMotor1/2`), so code discovers shooter motors by *name
  pattern* (`contains "shoot"`), not by exact name.
- Limelight REST API is on **port 5807**, not 5801. Pipeline 1 = `pipe_fiducial`. Do not poll
  faster than ~20 Hz or `getLatestResult()` returns null for seconds. `getStatus()` is a
  blocking HTTP call — never call it from the OpMode loop; use `isConnected()`.

---

## 2. What works

| Area | State |
|---|---|
| Autonomous paths | Tuned. Belt slip handled by capping follower power (`Ramp.java`). |
| Drivetrain | Robot-centric mecanum, heading hold, line lock, 2 s ramp, speed paddles (Rev pad M1/M2). |
| Turret | Tracks one AprilTag with a single PD loop. Real, working, on-target. |
| Turret sign | **Measured**: `AIM_DIR = -1`. Positive power moves the turret away from a positive tx. |
| Shooting | Distance → power table, battery-compensated, auto-spins on range, dpad trims. |
| Intake | Left trigger forward, left bumper reverse. |
| Limelight | Verified 35–46 fps, 24–34 ms latency, tags detected reliably in normal room light. |

---

## 3. What was tried and failed (do not repeat)

1. **Blind search sweep.** Sweeping for a tag never worked: at 0.1–0.3 power with a 54° FOV the
   turret crosses the whole view in a fraction of a second and sees nothing. `SEARCH_ENABLED`
   is off. When the tag is lost, hold still.
2. **Direction self-probe.** A fixed-direction nudge to discover the sign walked the turret
   14–30° — sometimes directly away from the tag — and lost it. Sign is a constant now.
3. **Box nudges + adaptive gain + far zone + dead-reckoned ±180 limits + tag memory.** Five
   controllers fighting. The dead-reckoned limit was a guess that silently froze the aim, and
   the adaptive gain could never decay once it overshot. All removed; one PD loop survives.
4. **Averaging two hive tags for the midpoint.** The midpoint jumps whenever one tag leaves the
   frame, which reads as "it found it and turned away". Lock one tag (latched 2 s).
5. **Velocity control on the flywheel.** Impossible without encoder feedback; see above.

---

## 4. Current constants worth knowing

```
TurretAim.AIM_DIR          -1        (measured, do not flip without re-testing)
TurretAim.KP/KD            0.03/0.008
TurretAim.MAX_POWER        0.15      (0.35 browned out the Limelight)
TurretAim.DEADBAND_DEG     2.5
TurretAim.SEARCH_ENABLED   false
TurretAim.DEG_PER_SEC      90        STILL A GUESS (turret rate never measured)
ShooterCalc.DIST_K         3.57      blue hive (verified 48 -> 48.0, 72 -> 72.0)
ShooterCalc.DIST_K_RED     3.20      red hive (48 in ta 0.00435, 72 in ta 0.00203)
ShooterCalc.SHOT_MIN_RANGE_IN 45     below this no speed reliably scores
ShooterCalc.TABLE          {45:2700, 48:2679, 60:2625, 79:2820}  wheel RPM - MEASURED
                                     48 = 10 makes, 60 = 10 makes, 79 = 15 makes (2026-11-21)
                                     NOT monotonic: the fixed hood needs more speed up close
CompetitionTeleOp.SHOOT_MODE        RANGE_TABLE  (closed-loop wheel RPM on the encoder)
CompetitionTeleOp.SHOOTER_RPM_AT_FULL_POWER 3430 (measured)
CompetitionTeleOp.SHOT_POWER_LATCH  on   (speed frozen per shot, re-latched on trim)
CompetitionTeleOp.SHOT_HOLD_DEG     6    (turret holds still while shooting, inside 6 deg)
CompetitionTeleOp.ALLIANCE          BLUE (all shooter tuning so far is RED; Auto Shot Test is red)
BLUE_HIVE_TAGS   {38,39,40,41,42,43,44,45}
RED_HIVE_TAGS    {30,31,32,33}       aim + range use the MIDPOINT of all visible hive tags
```

**Bumper/trigger split is deliberately different per OpMode:** Shooter Tune = right TRIGGER
shoots, right BUMPER reverses. Competition TeleOp = right BUMPER shoots, right TRIGGER reverses.
Trim direction is the same in both: **dpad DOWN adds power** (ball short), dpad up removes it.

**Ranging: index table rows by the number the robot reports, not by the tape.** At 48 in the
robot reads ~48, at 72 in it reads ~78-80 - the error grows with distance (lens distortion) but
it is repeatable to +-1 in at a given spot, which is all the table needs. Do not "fix" the tape
mismatch by retuning `DIST_K`; it only made the constant drift between visits. Both `DIST_K`
values above were measured with the tape from the **lens**, never from the chassis (a chassis
datum adds ~6-8 in).

**Flywheel encoder measured 2026-11-20** (Shooter Test, 12.9 V pack, 28 CPR read through
`turretShootMotor2`):

```
power   ticks/s   motor rpm   wheel rpm (x0.667)
0.25     940         2014         1343
0.50    1200         2571         1714
1.00    2380-2400    5100-5143    3400-3429
```

Linear to within 1 %: `motor rpm = 5143 x power`, `wheel rpm = 3430 x power`. That is 86 % of a
13.7:1 goBILDA's motor-shaft no-load speed at full power, so **28 CPR on the motor shaft is the
right convention**. The old note "expect 435 rpm at full power" was wrong: 435 is the gearbox
OUTPUT speed, not what this encoder reads. Constants updated to match
(`SHOOTER_RPM_AT_FULL_POWER 3430`, `SHOOTER_MAX_RPM 3500`, `SHOOTER_KF 13.7`).

Watch the battery: one 9 s hold at 25 % dragged the pack 12.3 -> 10.9 V and the wheel from 2314
to 1671 rpm in the same hold. Recharged, it rests at 13.4 V. Charge before measuring shots or the
table bakes in sag.

---

## 5. Known wrong right now

1. ~~**`DIST_K` is off for the hive tags.**~~ **Fixed 2026-11-20.** Hive tag measured at exactly
   48 in (lens -> tag centre) read `ta = 0.00552` -> `DIST_K = 48 x sqrt(ta) = 3.57`. Verified at
   72 in: `ta = 0.00246` -> reads 71.7-72.1 (spread is one tag vs two tags in frame). The inverse
   square holds exactly (ta ratio 2.24 vs distance ratio squared 2.25), so no offset term is
   needed. The old 2.59 came from scaling a 3.67 measured on a different-sized tag.
2. ~~**The shot table is still a guess.**~~ **Measured 2026-11-21.** 35 makes across three
   positions: {48, 2679} (10 makes), {60, 2625} (10), {79, 2820} (15, at tape 72). The loop held
   2738-2882 rpm while the pack sagged 12.6 -> 11.7 V. The old guess was 13 % low at 60 in.
   The table is NOT monotonic on purpose - the fixed hood needs more wheel speed at close range.
   Only the 48-79 band is measured; anything outside clamps to the end rows.
3. ~~**Closed-loop wheel RPM does not hold at the top of the range.**~~ **Resolved 2026-11-21.**
   The 3200 -> 2300 drop was saturation: 3200 is 93 % of the 3430 rpm ceiling. Held speeds inside
   the real range (2500-2900) are stable to +-2.5 %, which is why the measured table repeats.
   Keep every table row under ~2900 and the loop never saturates.
4. **`RATE_DEG_PER_SEC = 90`** (turret deg/s at full power) is a placeholder. Every integration
   of turret angle depends on it. Measurement is built: pad2 X in the TeleOp spins the turret for
   1 s at `TURRET_MANUAL_POWER` and logs `TURRET_CAL rate=.. deg/s`. It aborts if no tag is in view
   (2 s timeout) or if it hits the +/-90 stop.
5. **The tag map is empty.** `TagMap.BAKED` has no entries, so field-relative aim is learned at
   runtime instead of known up front.
6. **Starting pose is (0,0,0).** Set `START_X / START_Y / START_HEADING_DEG` to the blue
   loading-zone coordinates once measured.
7. **`FirstPedropathing` crashes on init** (follower never created). Do not select it; delete it.

---

## 6. Next steps, in order

1. ~~**Prove the closed-loop wheel RPM.**~~ **Done 2026-11-21** - held speeds inside 2500-2900 are
   stable to +-2.5 % across a pack sag, and that is what the table is built on.
2. ~~**Rebuild the shot table in RPM.**~~ **Done 2026-11-21** - 35 makes, rows {48, 2679}
   {60, 2625} {79, 2820}. The match TeleOp still interpolates from these, so re-check after any
   change to the hood, the wheel or the belt.
3. **Test the integrated OpMode end to end**: `Auto Shot Test` (drive + auto turret midpoint on red
   30-33 + table rpm on the trigger). Watch `table rpm` vs `wheel rpm now`, and confirm the turret
   sits between the hive tags rather than on an edge one. If `tx` twitches when a tag enters or
   leaves the frame, raise `TurretAim.DEADBAND_DEG` to 3.5.
4. **Measure the turret rate.** Competition TeleOp, turret parked backwards, left stick click to
   zero, tag in view, pad2 **X**. Take the `TURRET_CAL rate=.. deg/s` value into
   `TurretAim.DEG_PER_SEC` and `CompetitionTeleOp.TURRET_RATE_DEG_PER_SEC`.
5. **Bake the tag map**: drive the red hive (the robot is on red now), let each tag be seen from
   3+ positions, read the `TAGMAP id=.. x=.. y=..` lines, paste into `TagMap.BAKED`. Field aim no
   longer refits while parked (`SOLVE_MOVE_IN = 2.0`), so the map only learns when the robot moves.
6. **Set the starting pose** for whichever loading zone the match starts in.
7. **Then** turn on `POSE_CORRECTION` (range-only pose fixes) — not before 3 and 4 are done,
   because it corrects with the same model that would otherwise be wrong.

---

## 7. Calibration procedures that are already implemented

**Turret direction (30 s).** In Limelight Turret, with a tag in view and `tx` around +20, tap
dpad right (always +power). If `tx` grows, `AIM_DIR = -1`. If it shrinks, `AIM_DIR = +1`.

**Distance scale.** `python3 tools/ll_debug.py --calibrate <inches>` while the tag is centred,
or tap dpad up/down in an older build. Verify at two distances; if the two disagree by more than
5 %, the tag is not square to the camera or the tape was to the housing.

**Shot power.** Shooter Tune, one distance at a time, log with A. Three distances is enough for
linear interpolation to behave.

---

## 8. Debugging tools in this repo

- `tools/ll_debug.py` — laptop-side Limelight monitor. `--once` for a health snapshot,
  `--evaluate 10` to grade detection in the current lighting, `--calibrate 24` for `DIST_K`.
- logcat lines, one per second: `TELEOP_TELEM` (mode, sticks, ff, battery, rpm, tag),
  `LLTURRET_TELEM` (tx, error, power, search), `SHOOTER_TUNE` (distance, power),
  `TAGMAP` (learned tag positions).
- `adb -s <hub-serial> logcat -d | grep TELEOP_TELEM` works with the laptop on the hub's USB-C.
  Wireless adb over the robot's AP also works when 5555 is open.

---

## 9. 2026-11-22 game day — final state

**OpModes.** Group `1 Match` (top of the DS list): Blue/Red Auto (Garden), Blue/Red Auto
(Loading Zone), Blue/Red TeleOp, Unhinged. Group `9 Diagnostics`: Shooter Tune, Auto Shot Test,
Pinpoint Test, Shooter/Turret Test, Limelight Turret/Aim, Tuning, PidDriveTeleOp, Motor Direction
Test, Drive Mix Diagnostic. FirstPedropathing and TestAutonomous(Red/Blue) are unregistered but
kept in source.

**TeleOp drive.** 45 % cap, no throttle ramp, 3/s up / 6/s down slew (~150 ms), BRAKE on release
via `MecanumConstants.useBrakeModeInTeleOp(true)`. Heading PID and straight-line lock REMOVED —
raw stick turning. Intake works from both pads and is only gated while a shot is actually being
taken.

**Shooter.** One law, no boost/velocity handover:
`cmd = rpm/3430 + 0.0008*(rpm-measured) + 0.0012*integral(err)dt`, integral clamped +-1500 and
reset at zero command. The integrator is what makes it battery-independent; P-only left a standing
error of ~220 rpm. Feed opens only after the wheel holds SHOT_READY_RPM (200) for READY_HOLD_MS
(120 ms). AUTO_SHOOT idling is ON (turret within 12 deg) because a cold spin-up is 1.2-1.5 s of
pure motor torque and cannot be tuned away.

**Table** (wheel rpm, indexed by REPORTED range): {45,2700} {48,2679} {60,2536} {79,2820}.
Deliberately non-monotonic. Tape from the LENS. 60 in row verified 4/4 discs.

**Autos.** Pivot-then-straight legs (heading = travel or exact reverse, 1.5 in align), Ramp only on
leg 1, Ramp 0.05 -> 0.80 over 6 s. Garden: shoot preload then drive, +4 in into parking. Loading
zone: wait up to 18 s for own hive tag, aim 2 deg off-centre, shoot at table rpm -250, else drive;
park -8 in (red) / -7 in (blue). Blue garden uses its own explicit waypoints (same as red, travels
-x). Blue loading zone uses rotate180 mirroring. Debug logging: `AUTO_LEG`, `AUTO_POS`,
`AUTO_PATH`, `AUTO_SHOT`.

**Hardware open.** Pinpoint is dead on I2C (`cbExpected=5 cbRead=0`, ~1890/run; DS reports
"Error communicating with I2C device(s) 'pc'"). Config is correct and it enumerates. No odometry =
no auto pose, field aim and feed-forward auto-disable (see `HW_REPORT`). Use `Pinpoint Test` to
tell cable from device. Expansion Hub also browned out once and logged a full power loss; power
cycle restored module 3.

---

## 10. 2026-11-29 — shot cycle time (why a cycle felt endless)

The complaint was "it took SOO long to shoot into the hive". Reading the path, the time was not one
slow thing, it was four things in series. All four are now fixed in `CompetitionTeleOp`, each behind
a `@Configurable` flag so a match day can revert one without a rebuild.

1. **Spin-up waited for the turret.** `AUTO_SHOOT` only ran when `turretOnHive()` (tx within 12 deg)
   AND the tag was < 150 ms old. So: swing turret (~2 s at 0.22 power / ~20 deg/s), *then* spin
   (~1.3 s), then feed. Now `AUTO_SHOOT_NEEDS_TURRET = false`: the wheel spins as soon as a range
   exists. Aim and spin are independent axes and must run in parallel.
2. **Any tag gap killed the wheel.** Driving or collecting points the camera away from the hive, no
   fresh tag, no spin, cold start on return. Now `SPIN_MEMORY_MS = 3000`: the last good table rpm
   (`lastGoodRpm`) keeps the wheel warm for 3 s after the tag is lost.
3. **Two-button scoring.** The operator had to hold the shoot trigger AND the intake trigger while
   watching for the ready blip. Now `AUTO_FEED = true`: the shoot trigger spins and feeds, gated on
   the same wheel check. Left trigger stays manual for loading discs.
4. **Spin-up did not use the power it had.** The law starts at `ff = rpm/3430` (0.78 for the 48 in
   row), so a cold wheel accelerates at 78 % power. Now `SPINUP_BOOST`: full power while measured is
   more than `SPINUP_BOOST_RPM` (250) below target, integrator frozen during the boost. A power law
   cannot overshoot its own equilibrium, so the boost is free time; after each disc the same branch
   is the recovery boost.

Supporting changes:

- `FEED_ONE_SIDED` (default on): the feed gate is `err >= -SHOT_READY_RPM` and
  `err <= SHOT_READY_OVER_RPM` (120). A slow disc always falls short; a fast one only flies long.
  Symmetric +-200 was stalling bursts on the high side for no accuracy gain.
- After the first disc of a burst the gate is the instantaneous band (`wheelInBandNow()`), not the
  120 ms settle. The settle is still required for the first disc, so a spin-up sweep cannot fire.
- Intake set to `ZeroPowerBehavior.BRAKE`: it used to coast a half-speed disc into the flywheel
  during recovery, and that disc was the miss.
- `MANUAL` bulk caching on every Lynx hub + `clearBulkCache()` once per loop. Every `getVelocity()`,
  `getCurrent()` and voltage read was its own I2C round trip; loop time is now on telemetry
  (`loop ms / hubs`). Teams that measured this report 50 ms -> 16 ms loops and a visibly faster PID.
- `SHOT_TIMING` logcat line per disc: `ball=n press_to_ready=.. ready_to_ball=.. ball_gap=..`.
  That is the number that decides whether the burst actually flows; measure it before tuning
  anything else.

**Not changed, and why.** Turret traverse is still ~20 deg/s (MAX_POWER 0.22). 0.35 browned out the
5 V rail and dropped the Limelight off USB, so this is a power-supply problem, not a gain problem:
fix it with a separately powered Limelight (or a big cap on the 5 V rail) and only then raise
`TurretAim.MAX_POWER` and calibrate `TurretAim.DEG_PER_SEC` with the existing TURRET_CAL.

**Field data worth copying.** Infinity Tech Robotics (DECODE portfolio): 3 discs manually = 2.1 s,
one-button state machine = 0.8 s (62 %); RPM drop after a launch cost them 4-5 s of pause until PID
velocity recovery brought it under 1 s. Exodius: 3 shots / 0.9 s, replaced a kicker with a transfer
wheel for "instant feed". 18270: 3 discs / 1.5 s, limited by the kicker, three wheels for inertia.
The mechanical lesson is consistent: **more flywheel inertia + a transfer wheel, not a kicker**.

### Shot Bench (new diagnostic, `9 Diagnostics`)

The flywheel now carries four weights, so spin-up, droop and recovery all changed and none of them
should be guessed. `ShotBench` runs the TeleOp's exact law and measures three numbers in one press.

    A          run: spin up from rest, then feed continuously with the TeleOp's one-sided gate
    X          spin-up boost on/off - run A twice to price the boost
    dpad up/dn bench rpm +/-100        Y not used        B abort
    RT / LT    manual spin / manual feed

Logcat (`adb logcat -s BENCH BENCH_TRACE`):

    BENCH SPINUP 1230 ms boost=true rpm=2603 target=2679 V=13.1
    BENCH RESULT burst complete: spinup=1230 ms boost=true baseline=2671 discs=6
                 worst_droop=96 worst_off_speed=140 ms avg_gap=380 ms (~2.63 discs/s) min=2588

`discs` is detected from rpm dips (`DIP_RPM` 80), not a beam sensor: each dip = one disc, so the
depth is how much a disc steals, the width is how long the feeder is shut, and the spacing is the
real shot interval. With four weights expect a deeper-but-wider dip than a bare wheel.

How to read it: if `worst_off_speed` is small (< ~150 ms) the burst is already mechanical-throughput
limited and nothing else needs changing. If it is large, raise `SHOT_READY_OVER_RPM` (allow a fast
disc) or add overspeed for bursts rather than loosening the low side, which drops discs short.
