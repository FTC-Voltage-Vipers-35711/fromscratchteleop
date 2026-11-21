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
ShooterCalc.DIST_K         3.57      (verified 48 in -> 48.0, 72 in -> 72.0)
ShooterCalc.TABLE          {24:1540, 48:2060, 72:2570, 96:3090}  wheel RPM, still guesses
CompetitionTeleOp.SHOOT_MODE        RANGE_TABLE  (closed-loop wheel RPM on the encoder)
CompetitionTeleOp.SHOOTER_RPM_AT_FULL_POWER 3430 (measured)
CompetitionTeleOp.SHOT_POWER_LATCH  on   (speed frozen per shot, re-latched on trim)
CompetitionTeleOp.SHOT_HOLD_DEG     6    (turret holds still while shooting, inside 6 deg)
CompetitionTeleOp.ALLIANCE          BLUE (Shooter Tune is hard-wired to the RED hive for now)
BLUE_HIVE_TAGS   {38,39,40,41,42,43,44,45}
RED_HIVE_TAGS    {30,31,32,33,34}
```

**Bumper/trigger split is deliberately different per OpMode:** Shooter Tune = right TRIGGER
shoots, right BUMPER reverses. Competition TeleOp = right BUMPER shoots, right TRIGGER reverses.
Trim direction is the same in both: **dpad DOWN adds power** (ball short), dpad up removes it.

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
2. **The shot table is still a guess.** Those four rows are the old power guesses converted at
   3430 rpm/power, not measured shots. This is the last blocking item for a working auto-distance
   shot. See #7 in Next steps for the measured procedure — the tool now logs RPM rows.
3. **Closed-loop wheel RPM does not hold at the top of the range — observed 2026-11-20.** The
   TeleOp commanded ~3200 rpm; about 3 s later the wheel read ~2300 rpm and stayed there. 3200
   wheel rpm is 93 % of the 3430 rpm full-power ceiling measured at 12.9 V, and the pack sags to
   ~11.4 V under a two-motor load, so the loop is very likely saturated (asking for more speed
   than the pack can give), not mistuned. Before trusting closed loop: (a) cap the table at about
   85 % of the ceiling (~2900 rpm), (b) read `wanted rpm` vs `flywheel rpm now` at 2000 / 2600 /
   2900 and see where the actual falls short, (c) only then touch `SHOOTER_KP` (12.0 is hot for a
   two-motor wheel; 6.0 is the safer start) and check for integral windup.
   Why this matters: open-loop power drifted ~20 % between two sessions twenty minutes apart at
   the same command and voltage (0.63 gave 2314-2486 rpm at 22:11, 2686-2971 rpm at 22:20), which
   is what pushed the shooter to closed loop in the first place.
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

1. **Prove the closed-loop wheel RPM.** Shooter Tune or TeleOp, spin and watch `wanted rpm` vs
   `flywheel rpm now` at roughly 2000 / 2600 / 2900 wheel rpm. History says a 3200 command decays
   to 2300 within ~3 s (see Known wrong #3). If the actual plateaus below the command everywhere,
   cap the table under the ceiling; if it oscillates, drop `SHOOTER_KP` from 12.0 to ~6.0.
2. **Rebuild the shot table in RPM** (the big one, and the last blocker):
   - Restart Robot, select **Shooter Tune** (hard-wired to the RED hive tags for now).
   - Right **trigger** spins, left **trigger** feeds, **dpad down** = too short = more power.
   - Stand at 36 / 60 / 84 in (**hypotenuse: lens -> tag centre**, not floor to hive base).
   - Press **X** to start from the table value, fire, trim, and press **A** (bottom button, Cross)
     the moment a disc drops in. It logs `SHOOTER_TUNE {distance_in, wheel_rpm}` ready to paste.
   - Rows go into `ShooterCalc.TABLE`; keep them monotonic in distance.
3. **Measure the turret rate.** Competition TeleOp, turret parked backwards, left stick click to
   zero, tag in view, pad2 **X**. Take the `TURRET_CAL rate=.. deg/s` value into
   `TurretAim.DEG_PER_SEC` and `CompetitionTeleOp.TURRET_RATE_DEG_PER_SEC`.
4. **Bake the tag map**: drive the red hive (the robot is on red now), let each tag be seen from
   3+ positions, read the `TAGMAP id=.. x=.. y=..` lines, paste into `TagMap.BAKED`. Field aim no
   longer refits while parked (`SOLVE_MOVE_IN = 2.0`), so the map only learns when the robot moves.
5. **Set the starting pose** for whichever loading zone the match starts in.
6. **Then** turn on `POSE_CORRECTION` (range-only pose fixes) — not before 3 and 4 are done,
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
