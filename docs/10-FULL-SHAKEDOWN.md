# Full shakedown — the whole robot, start to finish

Updated 2026-12-13 after merging the flower intake and the first measured RPM points.
Branch `aarav-experiment`. Allow about 90 minutes with a charged battery.

Work top to bottom. Each step has a **PASS** — if you don't get it, stop and say so rather than
carrying it forward.

**Safety:** balls leave at 1600–2400 rpm. Glasses on, aim at a net or wall for anything that
shoots, and keep hands clear whenever the screen says the flywheel is on — it coasts for seconds
after you stop it.

---

## 0 · Deploy and check the config

```
git fetch origin && git checkout aarav-experiment
gradlew :TeamCode:installDebug
```

On the Driver Station, **Configure Robot** — every one of these must be present and spelled
exactly:

| Name | Type | Note |
|---|---|---|
| `leftfront` `rightfront` `leftback` `rightback` | DcMotor | goBILDA 5202/5203 |
| `turret1` `turret2` | **Continuous Rotation Servo** | |
| **`flower`** | **Servo** | **Control Hub servo port 0**, torque servo, POSITION mode |
| `transfer` `intakemain` | DcMotor | |
| `Flywheel` `flywheel_2` | DcMotor | capital F on the first |
| `odomcomp` | goBILDA Pinpoint | **never I2C bus 0** |
| `Webcam 1` | Webcam | |

**PASS:** `APEX TeleOp (auto-aim)` reaches INIT with no error.

---

## 1 · Flower intake — `T24 Flower Intake Test` · 10 min

The positions in the code (STOW 0.260, INTAKE 0.630, HOLD 0.500) were tuned on 11 December.
Re-check them, because a servo that overtravels can fight its own mount.

**SHARE** turns the servo on (it starts off so it cannot jump at INIT). **D-pad left/right** picks
a spot, **D-pad up/down** moves it. Drive at balls with the intake on and score each try with
**R2** (got it) / **L2** (missed) — the screen ranks the angles.

**PASS:** STOW folds fully clear, INTAKE reaches the floor, nothing binds at either end. If you
change anything, paste the printed lines into `RobotConstants.Flower`.

---

## 2 · TeleOp shakedown — `APEX TeleOp (auto-aim)` · 15 min

Two drivers. Run through every control once, on blocks, before you trust any of it.

### Gamepad 1 — DRIVER

| Control | Does | Check |
|---|---|---|
| Left stick | drive / strafe | ☐ |
| Right stick | turn | ☐ |
| **R2** click | intake IN on/off | ☐ |
| **L2** click | intake OUT on/off | ☐ |
| **R1** hold | belt up | ☐ |
| **L1** hold | belt back (un-jam) | ☐ |
| **D-pad LEFT** | **flower DOWN** | ☐ |
| **D-pad RIGHT** | **flower UP** | ☐ |
| **CROSS** | **flower HOLD** | ☐ |
| **TRIANGLE** | slow mode | ☐ |
| D-pad up/down | slow-mode speed ±5% | ☐ |
| **CIRCLE** | stop intake + belt, cancel the gunner's shot | ☐ |
| **SQUARE** | robot- ↔ field-centric | ☐ |
| **SHARE** | "the way I face now is forward" | ☐ |

### Gamepad 2 — GUNNER

| Control | Does | Check |
|---|---|---|
| **CROSS** | auto-aim + flywheel on/off | ☐ |
| **TOUCHPAD** | **shooter off/on — turret keeps tracking** | ☐ |
| **R2** tap | SHOOT ALL (gives up after 2.5 s, 3 buzzes) | ☐ |
| **L2 + R2** | shoot NOW, skip the aim check | ☐ |
| **CIRCLE** | stop everything (driver's pad buzzes 3×) | ☐ |
| **SQUARE** | forget target, look again | ☐ |
| **TRIANGLE** | moving-shot lead on/off | ☐ |
| D-pad up/down | RPM ±25 | ☐ |
| D-pad left/right | aim trim | ☐ |
| Right stick | turret by hand (auto-aim must be ON) | ☐ |
| **R1 / L1** hold | belt up / back | ☐ |
| **L3** | ACCURATE ↔ FAST burst | ☐ |
| **SHARE** | RPM table page | ☐ |

**PASS:** every box ticked, and the gunner's pad goes **green + buzzes** when the shot is ready.

### Drives straight

Push the left stick straight across the field, **right stick completely released**. Watch `HOLD`:

| Says | Meaning |
|---|---|
| `+12.3 deg err +0.4` | working |
| `off (driver turning, or parked)` | your right stick isn't reading zero → run **T21**, raise `STICK_DEADBAND` |
| `OFF -- PINPOINT FAULT` | Pinpoint not answering; check wiring and I2C bus |

**PASS:** crosses the field within a few inches of straight, `HOLD` error under ~2°.

### Velocity frame — free

INIT screen, read **`Vel frame`**. Then drive a few seconds **with the chassis turned 25–155°**
and look again. If it ever says **`MISMATCH`**, stop and tell me — every moving shot is leading the
wrong way on one axis.

---

## 3 · Shooting standing still — `T22 Shot Tuner` · 25 min ⟵ **the one that matters**

There are already two measured points (66 in = 2317 rpm, 74 in = 2335). **They are 8 inches apart,
which is not enough to know the shape of the curve.** You need points spread wide.

1. Fresh battery, balls loaded, square to the HIVE at about **40 in**.
2. **CROSS** — auto-aim and flywheel on. Wait for the buzz.
3. Top line must show `HIVE` and a distance. **Stand completely still.**
4. **R2** fires. Short → **D-pad UP**. Long → **D-pad DOWN**. Fire again.
5. Goes in → **D-pad RIGHT** saves it.
6. Repeat at roughly **40, 90, 110 in**.

Photograph the line beginning **`paste:`** and send it.

**PASS:** 4–5 saved points, and **4 of 4 standing still** from each.

> If it won't go in at any RPM at some distance, that's the hood, not the RPM. Check the `SHOT`
> line: anything above ~2400 rpm means the wheel can't recover between balls even if one shot works.

---

## 4 · Side-to-side aim — `T23 Turret Aim Tuner` · 10 min

**D-pad LEFT/RIGHT** nudges 0.5°, **D-pad UP** saves it for that distance. Two or three points.

**PASS:** balls land centred, not off one edge, at every distance in your table.

---

## 5 · Shooting on the move · 10 min

**Do not start this until step 3 passes.** A moving miss and a stationary miss look identical and
you'll chase the wrong one.

**Strafe across the HIVE. Do not charge at it.** Driving toward it changes the distance, which
moves the required RPM at up to 420 rpm/s — the wheel cannot track that and the shot never arms.
Moving *across* keeps the distance roughly constant.

Watch **`MOVING`**: it shows your speed and the lead being applied. At 40 in/s across at 65 in the
lead should be about **23° toward the direction you're moving**.

**PASS:** balls still go in while strafing at a brisk walking pace. Expect 1–2 in of miss, which is
well inside the CELL.

---

## 6 · The auto · 15 min

Robot in the parking zone, **back flat to the wall, turret straight forward**, touching its 4
pre-loaded POLLEN, front ball just short of the flywheel.

Pick `TIP AUTO (Red)` or `(Blue)`, **INIT**, read the checklist. Init is unlimited — fix things
here, not after START.

| Phase | What you'll see |
|---|---|
| 1 | Strafes 22 in clear — **LEAVE banked first** |
| 2 | Fires **3** POLLEN to tip |
| 3 | **Pauses 0.9 s** so the HIVE can finish tipping |
| 4 | Re-acquires the CELL that just came up, fires the spare into it |
| 5 | Parks with the intake running |

**It drives before it shoots. That is deliberate** — at the 62° hood the ball is still climbing
when it reaches the CELL from the start pose.

**PASS:** tips, then parks, inside 30 s. Even with the camera covered it should still leave and
park for 8 points.

---

## Two tape measurements worth more than any test above

**Which way round is the CELL opening?** 20 × 14 in. If the **14 in** side faces your shot, usable
range at 62° is **28–76 in**. If the **20 in** side does, **28–100 in**. Same robot, very different
game plan.

**Muzzle-to-CELL floor distance at the auto start pose.** The code says 23.2 in and the auto's
whole shape rests on it — but the manual says the HIVE is a single *central* structure, which on a
144 in field would sit near the middle. Either the Pedro frame is offset or that constant is wrong.

---

## What to send me

1. The **`paste:`** line from T22 (step 3) and the aim offsets from T23 (step 4)
2. The **`Vel frame`** line after driving turned
3. Any flower positions you changed in T24
4. The two tape measurements
5. Anything the screen says that isn't in the tables in [09-WHERE-WE-ARE.md](09-WHERE-WE-ARE.md)
