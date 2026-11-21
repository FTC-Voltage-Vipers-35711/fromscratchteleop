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
ShooterCalc.DIST_K         2.59      (see Known wrong #1)
ShooterCalc.TABLE          {24:0.45, 48:0.60, 72:0.75, 96:0.90}  PLACEHOLDER
CompetitionTeleOp.SHOOT_MODE        RANGE_POWER
CompetitionTeleOp.SHOOTER_VOLTAGE_COMP  true, nominal 13.0 V
CompetitionTeleOp.AUTO_SHOOT        true
CompetitionTeleOp.ALLIANCE          BLUE
BLUE_HIVE_TAGS   {38,39,40,41,42,43,44,45}
RED_HIVE_TAGS    {30,31,32,33,34}
```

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

1. **`DIST_K` is off for the hive tags.** At a tape-measured 48 in the robot reported 68 in.
   The formula is `range = DIST_K / sqrt(tag_area)`, so it scales linearly: the correct constant
   is `DIST_K = 3.67 × 48/68 ≈ 2.59`. That value is now in the code but **unverified** — check
   that 48 in reads 48 before trusting the shot table.
   Root cause is almost certainly tag size: a tag half the linear size of the calibration tag
   has a quarter of the area and reads twice as far. If the hive tags differ in size from the
   tag used for calibration, calibrate with **the hive tag itself**.
2. **The shot table is a guess.** Those four rows were never measured.
3. **`RATE_DEG_PER_SEC = 90`** (turret deg/s at full power) is a placeholder. Every integration
   of turret angle depends on it.
4. **The tag map is empty.** `TagMap.BAKED` has no entries, so field-relative aim is learned at
   runtime instead of known up front.
5. **Starting pose is (0,0,0).** Set `START_X / START_Y / START_HEADING_DEG` to the blue
   loading-zone coordinates once measured.
6. **`FirstPedropathing` crashes on init** (follower never created). Do not select it; delete it.

---

## 6. Next steps, in order

1. **Fix `DIST_K` with the hive tag**: tape 48 in from the lens to the tag centre, read
   `range in` on telemetry, set `DIST_K = current × 48 / reported`. Confirm at 72 in.
2. **Measure `RATE_DEG_PER_SEC`**: Turret Test, 0.18 power for 1 s, count the degrees swept,
   `rate = degrees / 0.18`.
3. **Build the shot table** (the big one):
   - Run **Shooter Tune**, wheel on right trigger, feed with left trigger.
   - Stand at 36 / 48 / 72 in (hypotenuse: lens → tag centre, not floor to hive base).
   - dpad up = too short, dpad down = too much; press **A** when it lands.
   - Send the `SHOOTER_TUNE d=.. power=..` lines; they go straight into `ShooterCalc.TABLE`.
4. **Bake the tag map**: drive the blue side, let each hive tag be seen from 3+ positions, read
   the `TAGMAP id=.. x=.. y=..` log lines, paste into `TagMap.BAKED`.
5. **Set the starting pose** for the blue loading zone.
6. **Then** turn on `POSE_CORRECTION` (range-only pose fixes) — not before 2 and 4 are done,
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
