# Test session: do these in order

One pass takes about an hour. **The order is not optional** — each step's numbers feed the next,
and step 2 in particular invalidates everything measured before it.

At each step there is a **PASS** line. If you do not get it, stop and fix that before moving on;
carrying a broken step forward is how a whole evening gets wasted.

**Safety:** balls leave at 1600–2400 rpm. Safety glasses. Point the robot at a net or a wall for
every step that shoots. Keep hands clear of the flywheel whenever the Driver Station says the
flywheel is on — it coasts for several seconds after you stop it.

---

## 0 · Get the code on (5 min)

```
git fetch origin
git checkout aarav-experiment
gradlew :TeamCode:installDebug
```

Then on the Driver Station, confirm the configuration has all of these. A missing name throws at
INIT and the OpMode dies before it does anything:

| Name | Type |
|---|---|
| `leftfront`, `rightfront`, `leftback`, `rightback` | DcMotor (goBILDA 5202/5203) |
| `turret1`, `turret2` | **Continuous Rotation Servo** |
| `transfer`, `intakemain` | DcMotor |
| `Flywheel`, `flywheel_2` | DcMotor (note the capital F on the first) |
| `odomcomp` | goBILDA Pinpoint — **never on I2C bus 0** |
| `Webcam 1` | Webcam |

**PASS:** `APEX TeleOp (auto-aim)` reaches INIT without an error.

---

## 1 · Does the turret move at all? — `T14 Turret Servo Test` (2 min)

| Press | Expect |
|---|---|
| **A** | servo 1 alone — note which way the **ring** turns |
| **B** | servo 2 alone — note which way the **ring** turns |
| **D-pad left** | both together: ring turns **LEFT**, smoothly, no buzzing |

**Read the RING, not the servo shafts.** Two shafts spinning opposite ways is *normal* on a
mirrored mount, and the code sends both servos identical pulse widths, so it cannot be making them
fight.

- Each alone turns the ring the **same** way → **correct. Change nothing.**
- Each alone turns the ring **opposite** ways → flip **one** flag (Square or Triangle), then
  re-confirm D-pad-left turns it **left**.
- Smooth but D-pad-left turns it **right** → flip **both**.

**PASS:** D-pad left turns the ring left, smoothly, and the bottom of the screen says
`Matches RobotConstants`.

---

## 2 · The turret's real speed — `T16 Turret Servo Cal` (5 min)

**This is the most important number on the robot.** Do not skip it and do not rush it.

### Stage 1 — `KS`

Hold **R1**. The power ramps up from zero. **Release the instant the turret first creeps.** That
power is `KS`.

Do it **eight times**: four turning left, four turning right, at turret angles around 0°, +90°,
−90° and −180° (press X to change direction). **Write down all eight and keep the LARGEST.**

Stiction is not the same all the way round the ring — a tight spot, a cable drag, a flat on a gear.
A floor that only clears the easy part leaves the turret parked short of the target *sometimes*,
which is far harder to chase than never arriving at all.

### Stage 2 — the speed

1. Press **SHARE** to reach stage 2.
2. Put tape on the turret ring and matching tape on the chassis, lined up.
3. Squeeze **right trigger** until the burst time reads **0.50 s**.
4. Press **Y once.** The turret runs at full power for exactly that long and stops by itself.
5. **Measure how far the ring actually turned** and enter that angle with the D-pad.

> **The screen starts at 90°.** On 8 December that default was accepted without measuring, which
> put 360°/s into the code. Your servos cannot exceed **130°/s** at the ring. Read the tape.

**PASS:** the burst turns **40–55°**. Over 65° means the reading is wrong — re-do it.

**Send me:** the eight `KS` numbers and the burst angle.

---

## 3 · Does it drive straight? — `APEX TeleOp (auto-aim)` (3 min)

Open field, nothing in the way. Push the left stick straight forward across the whole field and
**let go of the right stick completely.**

Watch the screen's **`HOLD`** line:

| It says | Meaning |
|---|---|
| `+12.3 deg  err +0.4 deg` | working — it is holding that heading |
| `off (driver turning, or parked)` | your right stick is not reading zero |
| `OFF -- PINPOINT FAULT` | the Pinpoint is not answering; check its wiring and I2C bus |

If it says `off` while you are not touching the right stick, your controller is resting off-centre.
Run **`T21 Controller + Lag Test`**, read the resting stick values, and raise
`Drive.STICK_DEADBAND` above whatever it shows.

**PASS:** the robot crosses the field within a few inches of straight, and `HOLD` shows an error
under about 2°.

---

## 4 · The flywheel — `T19 Flywheel PIDF Test` (5 min)

Fully charged battery. Press **A** to spin up, then feed balls through with **RT**.

Read off the screen and write down:
- **overshoot** and **settle time** on a speed change
- **how much RPM each ball costs the wheel**, and how long it takes to come back

That last pair is the whole reason four balls used to score two.

**PASS:** settles without overshooting more than about 100 rpm, and recovers from a ball in under
about 0.5 s.

**Send me:** the RPM lost per ball and the recovery time.

---

## 5 · RPM for each distance — `T22 Shot Tuner` (20 min) — **this is the one that fixes accuracy**

`Shoot.RPM_TABLE` is **empty** right now, on purpose: its old point was measured against the 78°
hood and is 620 rpm wrong at 62°. The physics is driving the RPM, which should be close but not
exact.

One person does everything on gamepad 1.

1. Park at about **40 in** from the HIVE, square to it. **Do not move while tuning a point.**
2. **CROSS** turns on auto-aim and the flywheel. Wait for **green** on the controller.
3. **R2** shoots.
4. Short → **D-pad up** (+25 rpm). Long → **D-pad down**. Shoot again.
5. When it goes in cleanly, **D-pad right SAVES** that distance and RPM.
6. Move back and repeat at roughly **40, 60, 80, 100 and 120 inches**.

Then photograph the **`TABLE`** line and send it to me, or paste it into
`RobotConstants.Shoot.RPM_TABLE` yourself and rebuild.

**PASS:** four or five saved points, and from each of them the robot makes **4 of 4** standing
still.

> If it will not go in at *any* RPM at a given distance, that is the **hood**, not the RPM. Check
> the `SHOT` line: if it reports a figure above about 2400, the wheel cannot recover between balls
> even if one shot works.

---

## 6 · Side-to-side aim — `T23 Turret Aim Tuner` (10 min)

Same idea, sideways: the shooter does not point exactly where the camera points, and the error is
different at different distances.

**D-pad left/right** nudges the aim 0.5° at a time. When the balls go in the middle, **D-pad up**
saves the offset for that distance. Two or three points is plenty.

**PASS:** balls land in the middle of the CELL, not off one edge, at every distance in your table.

---

## 7 · The velocity frame — free, just drive (2 min)

This one needs no OpMode. In `APEX TeleOp`, at the **INIT screen**, read the **`Vel frame`** line.

Then press START, **turn the robot about 90°**, and drive around for a few seconds. Go back and
look again.

| It says | Do |
|---|---|
| `FIELD-relative (...) -- constant says FIELD` | nothing, it is right |
| `undetermined (12/40 samples...)` | drive more, **with the chassis turned** — at heading 0 the test cannot tell |
| `MISMATCH: FIX Odo.VELOCITY_IS_ROBOT_RELATIVE` | **tell me.** Every moving shot is leading the wrong way on one axis |

---

## 8 · Shooting while moving (after 5 and 6 pass)

Do **not** attempt this until the robot makes 4 of 4 standing still. A moving miss and a
stationary miss look identical and you will chase the wrong one.

Then, and this matters more than any constant:

**Strafe ACROSS the HIVE. Do not charge AT it.**

Driving toward the HIVE changes the distance continuously, which moves the required RPM at up to
**420 rpm/s** — the wheel cannot keep up, so the shot never arms. Driving *across* keeps the
distance roughly constant, so only the aim has to lead, and that part works.

Watch **`MOVING`** on the screen: it shows your speed and the lead angle being applied. At 40 in/s
across at 65 in the lead should be about **23° LEFT if you are moving left**. If it leads the wrong
way, go back to step 7.

---

## 9 · The auto

Robot in the parking zone, **back flat against the wall, turret pointing straight forward**,
touching its **4 pre-loaded POLLEN**, front ball just short of the flywheel.

Pick `TIP AUTO (Red)` or `TIP AUTO (Blue)`, press **INIT**, and read the four-item checklist.
Init is unlimited — fix anything wrong *here*, not after START.

**It LEAVES first now, then shoots, then parks.** Do not be surprised when it drives before it
fires. At the 62° hood it cannot score from the start pose at all — only 23 in out, the ball is
still climbing when it reaches the CELL — so it strafes to 43 in first, where the ball arrives 34°
descending. The LEAVE points are banked before the shoot phase can eat the clock.

**Watch for:** does the turret still see the HIVE from the clear pose? It has to come round about
25°, which is well inside its travel, but confirm it on the `HIVE` line before trusting the auto.

Balls score **zero** in auto. The points are **HIVE TIP 20, PARK 5, LEAVE 3** = 28, and the shots
only matter because 3 POLLEN into the 3 already-staged NECTAR is what tips the HIVE.

**PASS:** it fires, then strafes clear and parks. Even with the camera covered it should still
leave and park for 8.

---

## What to send me

1. The eight `KS` numbers and the T16 burst angle (step 2)
2. RPM lost per ball and recovery time (step 4)
3. The `TABLE` line (step 5) and the aim offsets (step 6)
4. The `Vel frame` line after driving turned (step 7)
5. Anything the screen says that is not in the table in
   [07-TUNE-AND-DRIVE.md](07-TUNE-AND-DRIVE.md)

With 1 and 3 I can make the turret crisp and the shots land. Without them I am working from a
datasheet and a physics model.
