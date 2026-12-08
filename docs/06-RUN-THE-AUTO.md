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

## 2. Measure four numbers, once

The code is complete but four constants cannot be derived — only measured. Until you do this the
robot will move, but not well.

| Run this | Measures | Write it into |
|---|---|---|
| **`T16 Turret Servo Cal`** | `KS`, `RATE_AT_FULL_RAD_S` | `RobotConstants.Turret` |
| **`T17 Feeder Test`** | `FEED_PULSE_MS` (belt burst per shot) | `RobotConstants.Feed` |
| **`T13 Shooter Tuner`** stage 2 | real max flywheel RPM | `Shoot.MAX_FLYWHEEL_RPM` |

**T16** — hold R1 and release the instant the turret creeps; that power is `KS`. Do it from three
or four different angles and **keep the largest**: stiction is not uniform around the ring, and a
floor that only clears the easy part leaves the turret parked short of target *sometimes*, which is
harder to chase than never arriving. Then mark the ring and press Y once: the turret runs at full
power for a fixed burst (0.25 s, RT/LT to change) and stops by itself. Enter the angle it turned.
Aim for 60–150°; lengthen the burst if it turned less.

**T17** — the robot has no kicker, so a shot is a burst of **intake + transfer together** (as the
team's own `Shoot4Auto` feeds), and the burst stops by itself the moment the flywheel RPM dips
(the ball went through). Buttons match ApexTeleOp: hold **RB** to load until the front ball almost
touches the wheel, **A** for the flywheel (starts at 2350 rpm), wait for **READY** (the controller
buzzes), press **RT** once and count. One press must send exactly **one** ball. Two means
`FEED_PULSE_MS` is too long (d-pad left); none means too short (d-pad right). The screen says
whether each burst ended on the dip or on the timer. **B** stops everything.

**T13** — put the measured ceiling in `MAX_FLYWHEEL_RPM`. It is the in-range test for every shot, so
if it is optimistic the ballistics will call shots valid that the wheel can never reach, and the
auto waits forever on a flywheel that never settles.

Nothing any tuning OpMode shows is saved. Write the numbers into the code and rebuild.

---

## 3. Run it

Place the robot in the parking zone, **flat against the wall, facing 0°**, touching its **4
pre-loaded POLLEN**, with the **turret pointing straight forward** — with no position sensor, that
placement *is* the turret's zero for the whole match.

Load the POLLEN on the transfer belt with the **front ball just short of the flywheel**, as in T17.
Each shot is one belt burst of `FEED_PULSE_MS`, so a front ball sitting further back can take two
bursts to arrive, and the first shot is wasted.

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
| **0–11 s** | Shoot 3 POLLEN into the CELL, each released only when the solution, turret, flywheel and target estimate all agree |
| **+0.7 s** | Pause so the HIVE can finish tipping — firing at a tipping HIVE can void the tip (§10.5.1) |
| **next** | One spare shot, if the clock allows |
| **then** | Strafe clear of the HIVE and across the LEAVE line (G409: do not catch what the tipped CELL dumps) |
| **last** | Park |

**Balls score zero in autonomous.** The AUTO column is HIVE TIP 20, PARK 5, LEAVE 3 — and nothing
else. 28 is the per-robot maximum.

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

**The hood is at 78°.** The CELL opening is a pentagon **12.04 in deep, tilted 59.8°** — a
backward-leaning slot, not a hole in a table. A ball must arrive **descending about 30°** to pass
down the tube. At 78° it arrives at **75°**, which is 45° off the tube axis, so it clips the inside
instead of entering. It also puts NECTAR out of range past about 70 in. **50–60° is the fix**, and
no amount of code substitutes for it.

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
