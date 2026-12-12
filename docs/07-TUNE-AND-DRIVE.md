# Tune the robot, then drive it

Everything on one page: what the T-numbers are, the order to run them, and both drivers'
controls. Written 2026-12-11 for branch `aarav-experiment`.

---

## 0. Get the code onto the robot

```
git fetch origin
git checkout aarav-experiment
gradlew :TeamCode:installDebug
```

Needs Wi-Fi the first time (the Pedro command library downloads). **Build once at home**, not in
the pits. If the build fails with a file-lock error, pause OneDrive sync.

---

## 1. What the "T numbers" are

They are test OpModes. Each one **measures** a number the match code cannot work out for itself,
prints it on the screen, and you type it into `RobotConstants.java`.

**Nothing a T-OpMode shows is saved.** Photograph the screen. If you do not write the number into
the code and rebuild, the robot forgets it the moment the app restarts.

They are numbered so you can run them in order — each one depends on the ones before it. On the
Driver Station they are under **TeleOp**, in the groups `Test` and `Tuning`.

### The five that matter, in this order

| Run | Measures | Goes into | Why it is in this position |
|---|---|---|---|
| **T14 Turret Servo Test** | which way each servo turns | `Turret.REVERSE_SERVO_1/2` | Nothing else works until the turret turns. |
| **T16 Turret Servo Cal** | `KS`, `RATE_AT_FULL_RAD_S` | `RobotConstants.Turret` | Every turret gain is expressed against these two. |
| **T19 Flywheel PIDF Test** | overshoot, settle time, **RPM lost per ball** | `Shoot.KV`, `Shoot.KP` | If the wheel has not recovered, ball 2 goes short. |
| **T22 Shot Tuner** | RPM for each distance, **with real shots** | `Shoot.RPM_TABLE` | **This is what takes you from 2-of-4 to 4-of-4.** |
| **T23 Turret Aim Tuner** | aim offset per distance, with real shots | `Turret.AIM_OFFSET_TABLE` | Fixes "it is aimed slightly off", which differs with range. |

T22 and T23 are one-person OpModes — you drive, aim, shoot and save from a single pad.

### T14 — do the servos cooperate?

Press **A** = servo 1 alone. Press **B** = servo 2 alone. Note which way the **ring** turns each
time.

- Each alone turns the ring the **same** way, and both together turn it smoothly → **correct, change nothing.**
- Each alone turns the ring **opposite** ways → flip **one** flag (Square or Triangle), then
  re-check that D-pad-left still turns the turret **left**.

**Two servos whose output shafts visibly spin opposite ways is NORMAL on a mirrored mount.** The
code sends both servos identical pulse widths, so it cannot be making them fight — a disagreement
is mechanical. Do not flip a flag on a hunch: setting them unequal is what made auto-aim run away
on 8 December.

If the turret does not move at all, the far more likely cause is the angle estimate having drifted
into a soft limit, which zeroes the power. The screen now says `TURRET STALLED` or
`TURRET ANGLE LOST` when that happens.

### T16 — the turret's real speed

**This is the one number most worth getting right.** The code works out where the turret is
pointing by integrating this speed, so a wrong value is wrong twice: commands come out mis-scaled
*and* the angle estimate drifts.

1. **Stage 1 — `KS`:** hold **R1** to ramp the power up from zero. Release the instant the turret
   **first creeps**. That power is `KS`. Do it four times turning left and four turning right, at
   turret angles around 0°, +90°, −90° and −180°. **Keep the largest.** Stiction is not uniform
   around the ring, and a floor that only clears the easy part leaves the turret parked short of
   target *sometimes*, which is far harder to chase than never arriving.
2. **Stage 2 — `RATE_AT_FULL_RAD_S`:** tape the ring, tape the chassis, line them up. Raise the
   burst to **0.50 s** with the right trigger (to swamp spin-up). Press **Y once** — the turret
   runs at full power for exactly that long and stops by itself. **Measure how far the ring
   actually turned** and enter that angle with the D-pad.

> **Read the angle off the ring.** The screen *starts* at 90°, and on 8 December that default was
> accepted without measuring — which put 360°/s into the code when the servos can only manage
> 130°/s. Expect about **46°** from a 0.50 s burst. Accept 40–55°. **Anything over 65° is
> physically impossible** and means the reading is wrong.

### T19 — the flywheel

Shows overshoot, rise time, settle time, and how much RPM each ball costs the wheel. That last
number is the one that matters: it is why balls 2–4 fell short.

> **There are two flywheel controllers in this repo and only one runs in a match.** The live one
> is `Shooter.java`, tuned by `Shoot.KS / KV / KP`. The `Shoot.FLYWHEEL_P/I/D/F` set is read by
> **T7 only**, which uses a completely different SDK controller. Tuning those four changes nothing
> a match ever sees.

### T22 — RPM by distance (this is the big one)

Stand still at a distance. **R2** shoots. **D-pad up/down** changes the RPM by 25. When it goes
in, **D-pad right SAVES** that distance-and-RPM pair. Build **four or five points** from close to
far, photograph the `TABLE` line, and paste it into `Shoot.RPM_TABLE`.

`RPM_TABLE` is currently **empty** — on purpose. Its old single point (65.5 in = 2450 rpm) was
measured against the 78° hood, and at the new 62° hood that same spot wants about **1830 rpm**. A
table point *overrides* the physics, so keeping it would have put every shot 620 rpm long.

### T23 — aim offset by distance

Same idea sideways: the shooter does not point exactly where the camera points, and the error
differs with distance. **D-pad left/right** nudges the aim, **D-pad up** saves it for this
distance.

### Also useful

| | |
|---|---|
| **T4 Hive Tracker Test** | Read the **elevation** figure at ~65 in. Near 0° means the camera is aimed well. Near −20° means it is aimed too high and the HIVE drops out of frame at range. |
| **T13 Shooter Tuner** stage 2 | Ceiling test: hold Triangle until the RPM stops climbing. That is the real `MAX_FLYWHEEL_RPM`. Already measured at 2919. |
| **T20 Intake + Transfer Test** | The belt percentages, live. |
| **T21 Controller + Lag Test** | Stick drift, Wi-Fi packet rate, loop time. Run it if the robot feels laggy — it tells you whether the delay is the air or the code. |
| **T17 Feeder Test** | Proves a volley empties all four balls. |

---

## 2. Driving: APEX TeleOp (auto-aim)

Two players. **Gamepad 1 drives everywhere and runs the intake. Gamepad 2 does everything else.**

All names below are the ones **printed on a PS4 pad**, and the code reads the matching field. (It
used to say "CROSS (X)" for auto-aim while `x` is the SQUARE button — which was bound to *forget
target*.)

### Gamepad 1 — DRIVER

| Control | Does |
|---|---|
| Left stick | drive and strafe |
| Right stick | turn |
| **R2** (click) | intake IN, on/off |
| **L2** (click) | intake OUT (reverse), on/off |
| **R1** (**hold**) | belt up |
| **L1** (**hold**) | belt back — un-jam |
| **TRIANGLE** | slow mode on/off |
| D-pad up/down | slow-mode speed ±5% |
| **CIRCLE** | stop the intake and belt, **and cancel the gunner's armed shot** |
| **SQUARE** | robot-centric ↔ field-centric |
| **SHARE** | field-centric: "the way I am facing now is forward" |

**Release the turn stick and the robot holds its heading.** Touch the stick and it hands the axis
straight back. The screen's `HOLD` line says which. If it says `PINPOINT FAULT` the hold is off and
the robot will veer — that is worth knowing mid-match.

R1 and L1 are **holds now, not toggles.** Both pads share the belt, and a shared toggle meant
simultaneous presses cancelled out and nobody could tell who owned it, or that it had been left on.

### Gamepad 2 — GUNNER

| Control | Does |
|---|---|
| **CROSS** | auto-aim + flywheel on/off |
| **R2** (tap) | **SHOOT ALL.** Waits for READY, then fires. Gives up after 2.5 s with three rumbles. |
| **L2 + R2** | shoot NOW, skip the aim check |
| **CIRCLE** | stop everything (also stops the driver's intake — their pad rumbles 3× so they know) |
| **SQUARE** | forget the target, look again |
| **TRIANGLE** | moving-shot lead on/off |
| D-pad up/down | farther / shorter — RPM ±25 |
| D-pad left/right | aim trim |
| Right stick | turn the turret by hand (**auto-aim must be ON**) |
| **R1 / L1** (hold) | belt up / back |
| **L3** (stick click) | **ACCURATE ↔ FAST** burst |
| **SHARE** | RPM table page |

**L3 matters more than it looks.** ACCURATE makes each ball wait for the wheel to come back to
speed; FAST sends all four non-stop. FAST was the default until 11 December and is why four balls
scored two — four balls through the wheel in 0.9 s is one long speed dip, so ball 1 leaves right
and balls 2–4 leave slow. **ACCURATE is now the default.** Use FAST only to empty the robot in the
last seconds, or to clear a jam.

### The controller light tells the gunner the state

| Colour | Meaning |
|---|---|
| blue | auto-aim off |
| red | no target |
| orange | tracking, not ready |
| **green** | **READY — pull R2** |
| purple | shooting |

The pad also buzzes once the moment READY arrives, so the gunner does not have to watch the screen.

---

## 3. Reading the screen

| Line | What to look at |
|---|---|
| `HIVE` | `LIVE` = camera has it. `MEMORY 2.3s drift 1.2 of 3.7 in` = aiming from odometry, still fine to shoot. `MEMORY DRIFTED` = drive closer. |
| `SHOT` | distance → RPM needed, and what the wheel is doing |
| `MOVING` | robot speed and the lead angle being applied |
| `HOLD` | the heading being held, and the error |
| `TURRET` | angle, and whether it is on camera or dead reckoning |
| `SYSTEM` | loop ms, camera fps, battery volts |

**The HIVE does not have to be in view to shoot.** It is a fixed structure, so once the camera has
seen it the robot keeps aiming from odometry. The old code threw the target away after 1.5 seconds;
it now holds it for about 184 inches of driving or 324° of turning, and tells you how much of the
budget is used.

---

## 4. If something goes wrong

| Screen says | Meaning |
|---|---|
| `Unable to find a hardware device with name "..."` | Missing from the robot configuration |
| `TURRET STALLED` | The camera says the turret is not turning although it is being driven. Jam, hard stop, or servos fighting — run T14. |
| `TURRET ANGLE LOST` | The angle estimate has drifted past recovery. Re-INIT with the turret straight forward. |
| `HOLD: PINPOINT FAULT` | Heading hold is off; the robot will veer. Check the `odomcomp` wiring. |
| `MEMORY DRIFTED ... drive closer` | Odometry has drifted too far since the last sighting to trust the shot. |
| `NO SOLUTION: out of range` | Too far for the hood, or `MAX_FLYWHEEL_RPM` is optimistic |
| `FLYWHEELS DISAGREE` | `REVERSE_FLYWHEEL_2` is wrong; the two motors are fighting |
| `JAMMED?` | Ball stuck against the wheel; held 1.5 s before it reports |
| `Shot timed out` | R2 was armed but READY never came. The reason is printed after it. |
| Belt says `held for the shot` | Correct — the belt is deliberately stopped while a shot is armed |

---

## 5. Still not measured

Everything below is derived or assumed, not measured on this robot. None of it stops the robot
running; all of it makes it better.

- **`RATE_AT_FULL_RAD_S = 1.6 rad/s`** — from the goBILDA 25-3 datasheet at the Hub's 5 V rail
  through the 4.333:1 reduction, biased low and hard-clamped to a physical ceiling. **Run T16.**
- **`KS = 0.129`** — measured once, turning left. T16's own instructions say to repeat and keep the
  largest. **Run T16 stage 1 eight times.**
- **`RPM_TABLE`** — empty. The physics is driving it, calibrated to within ~2% at the old hood but
  extrapolated to the new one. **Run T22.**
- **`AIM_OFFSET_TABLE`** — empty. **Run T23.**
- **Camera pitch (42.5°)** — whether the HIVE stays in frame at range depends on how high the tags
  actually sit, which is not in the code. **Run T4 and read the elevation.** Do not re-aim the
  camera before that: lowering it would cost every sighting inside about 56 inches.
- **The four odometry drift coefficients** — deliberately pessimistic. The gunner's screen shows
  drift against budget, so a wrong one shows up as a small drift figure while shots visibly miss.
