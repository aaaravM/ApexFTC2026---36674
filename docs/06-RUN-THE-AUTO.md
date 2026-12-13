# Run the autonomous

One button, 30 seconds, 28 points. This is the whole procedure.

---

## 0. Get the code and deploy

```
cd <your FTC-2026 folder>
git checkout main
git pull origin main
gradlew :TeamCode:installDebug
```

Needs Wi-Fi the first time: the Pedro Ivy command library has to download.
**Build once at home before an event**, not in the pits.

---

## 1. Add the camera to the robot configuration

Plugging the camera in is not enough — the SDK only hands out cameras that exist in the
configuration, and this is the single most common reason the first run does nothing.

Driver Station → **⋮** → **Configure Robot** → open your **active** config → **Scan** →
the webcam appears under USB Devices → name it exactly **`Webcam 1`** → **Done** → **Save**.

Also confirm these are in the config, or the OpMode throws at INIT:

| Name | Type |
|---|---|
| `turret1`, `turret2` | Continuous Rotation Servo |
| `transfer` | DcMotor |
| `Flywheel`, `flywheel_2` | DcMotor |
| `intakemain` | DcMotor |
| `odomcomp` | goBILDA Pinpoint (never on I2C bus 0) |

Optional — the code runs without them: `kicker` (Servo) and `ball_color` (colour sensor). The
robot has neither today (its `rewire` config, read off the Control Hub on 2026-12-07), so the belt
feeds the flywheel directly and the auto assumes POLLEN.

---

## 2. Tune it first

**See [07-TUNE-AND-DRIVE.md](07-TUNE-AND-DRIVE.md)** for the T-numbers, the order to run them in,
and both drivers' controls. The short version, for the auto specifically:

| Run this | Measures | Write it into |
|---|---|---|
| **`T14 Turret Servo Test`** | which way each servo turns the ring | `Turret.REVERSE_SERVO_1/2` |
| **`T16 Turret Servo Cal`** | `KS`, `RATE_AT_FULL_RAD_S` | `RobotConstants.Turret` |
| **`T22 Shot Tuner`** | RPM for each distance, with real shots | `Shoot.RPM_TABLE` |

`RPM_TABLE` is currently **empty** and the physics is driving the RPM. The physics reproduced the
team's own 78°-hood measurement to within 2%, but it is extrapolated to the 62° hood, so expect it
to be close rather than exact until T22 has four or five saved points in it.

**Nothing any tuning OpMode shows is saved.** Write the numbers into the code and rebuild.

---

## 3. Run it

Place the robot in the parking zone, **flat against the wall, facing 0°**, touching its **4
pre-loaded POLLEN**, with the **turret pointing straight forward** — with no position sensor, that
placement *is* the turret's zero for the whole match.

Load the POLLEN on the transfer belt with the **front ball just short of the flywheel**, as in T17.
The auto fires all four in one continuous volley (stops after `VOLLEY_MAX_MS`, 1.5 s), so a ball
left far back in the intake may not make it out in time.

Select **`TIP AUTO (Red)`** or **`TIP AUTO (Blue)`**. Press **INIT** and read the four-item
checklist. Init is unlimited, so fix anything wrong here rather than after START.

```
 1 turret straight forward   CR est +0.0deg ...
 2 4 POLLEN pre-loaded       contacting the robot
 3 HIVE seen                 YES  RED SCORING  23 in
 4 flywheel                  1585 / 1585 rpm  READY
```

Item 3 saying **NO** means nothing will fire — no sighting, no range, no RPM. The turret sweeps
±45° looking for it, so give it a few seconds; if it still says NO, the camera or the config is
wrong. Item 4 only spins up once item 3 is YES, because the RPM comes from the range.

Press **START**.

---

## What it does, and why that is all it does

| | |
|---|---|
| **first** | Strafe 22 in clear of the HIVE and across the **LEAVE** line — 3 points banked before anything can go wrong |
| **then** | Wait until the solution, turret, flywheel and target all agree, then fire **4 POLLEN**, each one waiting for the wheel to come back to speed |
| **last** | **Park** back on the start pose |

**The shot moved to after the LEAVE on 2026-12-11, and this is why.** The CELL's aim point is
about 26 in above the muzzle, and from the start pose the HIVE is only **23.2 in** of floor
distance away — so at the 62° hood the ball is **still climbing, about 21° above horizontal**, when
it arrives. The CELL is a 12 in deep slot whose tube axis wants the ball arriving ~30°
*descending*. It could not go in at any RPM.

From the clear pose the HIVE is **43.1 in** away, the ball arrives **34° descending** (4° off the
tube axis) and needs 1642 rpm. Same two drive paths, just resequenced — and it also satisfies G409
more easily, since the robot is already clear before the POLLEN go in.

**Balls score zero in autonomous.** The AUTO column is HIVE TIP 20, PARK 5, LEAVE 3 — and nothing
else. 28 is the per-robot maximum.

### The timeline, simulated

Pedro's own tuned limits (44 in/s strafe, 70 in/s² natural deceleration) make a 22 in strafe a
triangular profile peaking at 36 in/s — 1.23 s of motion plus about 0.4 s of settling.

| Phase | Duration | Clock |
|---|---|---|
| Strafe to the clear pose (**LEAVE banked**) | 1.63 s | 0.0 → 1.6 |
| Turret and flywheel settle | 0.25 s | 1.6 → 1.9 |
| Volley, 4 balls with recovery gating | 1.11 s | 1.9 → 3.0 |
| Strafe back to park | 1.63 s | 3.0 → 4.6 |
| **Total** | **4.6 s** | **of 30** |

**25 seconds of slack.** The `SHOOT_BUDGET_MS` and `DRIVE_BUDGET_MS` figures in the code are
ceilings, not durations — they exist so a failure cannot hang the match, and at 11 s and 6.5 s they
are many times what the phases actually need.

Do not try to "use" the slack. Balls score nothing in auto, and a second HIVE tip is not available:
tipping rotates an **empty** CELL upward, and that one needs the full 8 POLLEN.

### The strafe is only possible because the turret leads

During the move the HIVE's bearing swings 17° and the robot passes it at up to 36 in/s, so the
**line-of-sight rate peaks near 64°/s**. The turret tracks that using the feedforward added on
2026-12-11, needing 0.73 of the 0.85 power available. Without it a proportional loop would lag by
`64 / KP_RATE` ≈ **26°**, which is close to the edge of the camera's 35° half-field — so the tag
would likely drop out mid-strafe and have to be re-acquired at the clear pose.

The reason three shots is enough: setup stages **3 NECTAR in your upward CELL**, you start with
**4 POLLEN**, and the HIVE is calibrated to tip at **3 POLLEN + 3 NECTAR** (Event Field Setup Guide
§12). So three pre-loads tip it with no collecting at all, and the fourth is your spare.

Do not chase a second tip. Tipping rotates an **empty** CELL up, and that one needs the full 8
POLLEN.

---

## If something goes wrong

| Telemetry | Meaning |
|---|---|
| `Unable to find a hardware device with name "..."` | Step 1 — missing from the config |
| Item 3 stuck on NO | Camera not streaming, or the HIVE is outside the sweep |
| `NO SOLUTION: out of range` | Too far, or `MAX_FLYWHEEL_RPM` is above what the wheel reaches |
| `SPINNING` forever | Flywheel never settles — check the fault line below it |
| `NO SPEED READING` | Flywheel has power but its encoder reads ~0: check the `Flywheel` motor's encoder cable |
| `JAMMED?` | Ball stuck against the wheel; held for 1.5 s before it reports |
| `TURRET +12.3 deg` | Still slewing. If it never settles, `KS`/`KP_RATE` need T16 |
| Fires 0 shots, still parks | Working as designed — the timers guarantee LEAVE + PARK |

---

## Two things worth more than any software change

**The hood was rebuilt at 62°** (2026-12-11, was 78°). The CELL opening is a pentagon **12.04 in
deep, tilted 59.8°** — a backward-leaning slot, not a hole in a table, so a ball must arrive
**descending about 30°** to pass down the tube rather than clip the inside.

At 78° it arrived at **75–77° at every distance**, which is 45° off the tube axis. Worse, the RPM
it needed was simply unavailable: 2727 rpm at 80 in and 3027 at 100 in against a measured 2919 rpm
ceiling, so **the far half of the field could not be reached at all**. At 62° the same shots want
2027 and 2220 rpm, usable range goes from about 70 in to about 120 in, and 30° of arrival — dead on
the tube axis — happens at 40 in of floor distance.

Mid-field RPM dropping by ~580 also hands back the flywheel's recovery authority (287 rpm of
correction headroom at 2450, versus 1071 at 1820), which is the other half of why four balls
scored two.

**The turret has no position sensor.** It works — the camera rides the turret, so the target's
bearing in the camera frame is the aiming error directly, and vision corrects the dead-reckoned
angle. But goBILDA's **5-Turn Dual Mode servo** (2000-0025-0503, $49.99, same speed and torque as
what is fitted) closes the loop inside the servo against its own potentiometer, so the turret knows
where it is the moment it powers on. Two of them delete dead reckoning, drift, homing, and the
failure where the turret loses track of itself and cannot tell it is about to tear out the camera
wiring. Set `Turret.USE_POSITION_SERVOS = true` and the hardest part of that file stops mattering.

---

## Still approximate, and flagged in the code

- `Hive.NOMINAL_FIELD_X/Y` — only aims the search sweep; a few inches off costs a little slew.
- `TipAutoRed.CLEAR_OFFSET_Y_IN` — 22 in. Drive it once and confirm it clears the HIVE and crosses
  the LEAVE line.
- `TipAutoBlue`'s start pose — a mirror about y = 72. Drive it before a match.
- Camera intrinsics — from the lens datasheet, not a calibration. Run `tools/vision/calibrate.py`
  when there is time; expect `fx` around 905–940 at 1280 wide.
- `Turret.RATE_AT_FULL_RAD_S` — 1.6 rad/s, derived from the servo datasheet through the 4.333:1
  reduction and biased low, not measured. **Run T16 stage 2 and read the angle off the ring.**
- `Turret.KS` — 0.129, measured once turning left. Repeat it eight times and keep the largest.
- `Shoot.RPM_TABLE` and `Turret.AIM_OFFSET_TABLE` — both empty. T22 and T23 fill them with real shots.
- Whether the camera can see the HIVE at range — depends on how high the tags sit, which is not in
  the code. **Run T4 and read the elevation at about 65 in.** Near 0° is healthy; near −20° means
  the mount is too high. Do not lower it before measuring: that would cost every sighting inside
  about 56 in.
