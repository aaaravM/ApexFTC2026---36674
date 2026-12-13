# How to run each test — button by button

Every button below was read out of the OpMode source, not remembered. PS4 names throughout.

**All four tuning tests are gamepad 1 only.** Plug gamepad 1 in and assign it with
**OPTIONS + CROSS**.

> **Trap, in T22 and T23:** at the INIT screen **CIRCLE = RED, SQUARE = BLUE**. After you press
> START those same two buttons become setting controls. Pick your alliance *before* START.

---

# T24 — Flower Intake Test

**Driver Station → TeleOp → `T24 Flower Intake Test` → INIT → ▶**

The servo starts **OFF** so it can't jump when you hit INIT.

### Set the positions

1. **Press SHARE.** The servo powers up and jumps to whatever spot is selected. Screen top shows
   the spot name.
2. **Press D-pad RIGHT** to step to the next spot, **D-pad LEFT** for the previous.
   The four spots cycle: `STOW → INTAKE → HOLD → EXTRA → STOW …`
3. With a spot selected, **hold D-pad UP** to move it one way, **hold D-pad DOWN** the other.
   It keeps moving while you hold.
4. Step through all four and check:
   - **STOW** — folded fully up, clear of everything
   - **INTAKE** — down at floor level where a ball is
   - **HOLD** — part way, holding a ball
   - **EXTRA** — spare, use it or ignore it
5. **Press CROSS** to jump back to the previous spot. Press it repeatedly to flip between two
   spots and watch for binding at either end.

**If the step size is too coarse or too fine:** press **CIRCLE** until the screen says `STEP`,
then **TRIANGLE** = bigger, **SQUARE** = smaller. Steps are 0.002 / 0.005 / 0.01 / 0.02 / 0.05.

### Score which angle actually picks balls up

6. **Press R1** to turn the intake on. (**Hold L1** to run it backward.)
7. Drive at a ball with the sticks (half speed).
8. **Pull R2** if it picked the ball up. **Pull L2** if it missed. The pad buzzes either way.
9. Do that ten or so times per angle. The screen ranks the angles by success rate.
10. **Press L3** (click the left stick) to wipe the scores and start over.

### Finish

11. **Press SHARE** to switch the servo off.
12. Photograph the lines near the bottom of the screen — they're ready to paste into
    `RobotConstants.Flower`.

**Done when:** STOW folds fully clear, INTAKE reaches the floor, nothing binds at either end.

---

# T22 — Shot Tuner (the RPM table)

**Driver Station → TeleOp → `T22 Shot Tuner (PIDF + RPM by distance)` → INIT**

Fresh battery. Balls loaded. Robot square to the HIVE at about **40 in**.

1. **At the INIT screen, press CIRCLE for RED or SQUARE for BLUE.** Check the `ALLIANCE` line.
2. Turret pointing **straight forward**, robot **still**.
3. **Press ▶ START.**

### Tune one distance

4. **Press CROSS.** Auto-aim and the flywheel come on.
5. Wait for the controller to **buzz** — that's READY.
6. Check the top of the screen shows `HIVE` and a distance in inches. If it says NOT SEEN, move
   until the camera can see it.
7. **Stand completely still.** Hands off the sticks.
8. **Pull R2.** It fires.
9. Watch where the ball lands:
   - **Short** → **press D-pad UP**
   - **Long** → **press D-pad DOWN**
   - Each press changes the RPM by the step shown on screen (starts at 25).
10. **Pull R2** again. Repeat 9–10 until it goes in cleanly.
11. **Press D-pad RIGHT to SAVE.** The pad buzzes and the screen says `SAVED`.

### Then the other distances

12. Drive back and repeat steps 6–11 at roughly **90 in** and **110 in**.
    You already have points at 66 and 74 in from Thursday — **you need the far ones.**

### Finish

13. Near the bottom of the screen is a line starting **`paste:`**. **Photograph it.**
    It is the whole table as one line of Java.

**Other buttons you may want:**

| Press | Does |
|---|---|
| **D-pad LEFT** | delete the saved point nearest where you're standing |
| **R1** | intake on/off |
| **hold L1** | intake and transfer backward (un-jam) |
| **L2 + R2** | fire now, skipping the aim check |
| **CIRCLE** | cycle which setting TRIANGLE/SQUARE change |
| **TRIANGLE / SQUARE** | that setting up / down |
| **SHARE** | put the flywheel settings back to default |

To change the RPM step size: **CIRCLE** until the screen says `RPM STEP`, then **TRIANGLE** /
**SQUARE**. Choices are 1, 5, 10, 25, 50.

**Leave KV, KP, FILTER and BOOST alone.** They're the flywheel loop, they're fine, and changing
them mid-session will confuse the RPM numbers you're trying to measure.

**Done when:** four or five saved points, and **4 of 4 go in standing still** at each.

---

# T23 — Turret Aim Tuner (left/right offset)

**Driver Station → TeleOp → `T23 Turret Aim Tuner (shoots)` → INIT**

Same setup as T22. Do this *after* T22, not before.

1. **At INIT: CIRCLE = RED, SQUARE = BLUE.**
2. Turret straight forward, robot still. **▶ START.**
3. **Press CROSS** — auto-aim and flywheel on. Wait for the buzz.
4. Park at about **65 in**. Stand still.
5. **Pull R2.** It fires.
6. Watch which side of the CELL it lands on:
   - Landed **right** of centre → **press D-pad LEFT** (aims 0.5° left)
   - Landed **left** of centre → **press D-pad RIGHT**
7. **Pull R2** again. Repeat until balls land in the middle.
8. **Press D-pad UP to SAVE** the offset for this distance. The pad buzzes.
9. Move to about **40 in** and repeat 5–8. Then about **100 in**.

**Other buttons:**

| Press | Does |
|---|---|
| **D-pad DOWN** | delete the saved offset nearest here |
| **L3** (left stick click) | moving-shot lead on/off |
| **R1** | intake on/off |
| **hold L1** | intake + transfer backward |
| **CIRCLE** | cycle setting: SPEED (KP) / MAX POWER / STOP ZONE / RESTART |
| **TRIANGLE / SQUARE** | that setting up / down |
| **SHARE** | turret settings back to default |

**Done when:** balls land centred, not off one edge, at every distance in your table.

---

# APEX TeleOp — the control check

**Driver Station → TeleOp → `APEX TeleOp (auto-aim)` → INIT**

1. **At INIT: CIRCLE = RED, SQUARE = BLUE.** Check the `ALLIANCE` line.
2. Turret straight forward, robot still. **▶ START.**

### Gamepad 1 — press each once, tick it off

| Press | Should happen | ☐ |
|---|---|---|
| Left stick | drives and strafes | ☐ |
| Right stick | turns | ☐ |
| **R2** | intake runs IN. Press again, stops | ☐ |
| **L2** | intake runs OUT. Press again, stops | ☐ |
| **hold R1** | belt runs up, stops when you let go | ☐ |
| **hold L1** | belt runs back | ☐ |
| **D-pad LEFT** | flower goes DOWN. Screen `FLOWER` says INTAKE | ☐ |
| **D-pad RIGHT** | flower goes UP. Screen says STOW | ☐ |
| **CROSS** | flower to HOLD. Screen says HOLD | ☐ |
| **TRIANGLE** | slow mode on, pad buzzes | ☐ |
| **CIRCLE** | intake and belt stop | ☐ |
| **SQUARE** | screen `DRIVE` flips robot ↔ FIELD-centric | ☐ |
| **SHARE** | field-forward reset, pad buzzes | ☐ |

### Gamepad 2 — same

| Press | Should happen | ☐ |
|---|---|---|
| **CROSS** | flywheel spins up, screen shows AUTO-AIM on | ☐ |
| **TOUCHPAD** | flywheel stops but the turret keeps tracking | ☐ |
| **R2** (with balls, aimed) | fires. Pad went green + buzzed first | ☐ |
| **L2 + R2** | fires immediately, no aim check | ☐ |
| **SQUARE** | target forgotten, turret starts hunting | ☐ |
| **TRIANGLE** | screen `MOVING` flips lead ON ↔ OFF | ☐ |
| **D-pad UP / DOWN** | screen `TRIMS` rpm changes ±25 | ☐ |
| **D-pad LEFT / RIGHT** | screen `TRIMS` aim changes ±0.5° | ☐ |
| **Right stick** | turret moves by hand | ☐ |
| **L3** | screen `TRIMS` flips ACCURATE ↔ FAST | ☐ |
| **CIRCLE** | everything stops, GP1 buzzes 3× | ☐ |

### Two checks that need no buttons

**Drives straight:** push the left stick straight across the field, **right stick completely
released**. Watch the `HOLD` line — it should show a held heading and an error under about 2°.
If it says `off (driver turning, or parked)` your stick isn't reading zero.

**Velocity frame:** read the `Vel frame` line. Drive a few seconds **with the robot turned
sideways to where you started**, then read it again. If it ever says **MISMATCH**, stop and tell me.

---

# TIP AUTO

1. Robot in the parking zone, **back flat against the wall**, **turret pointing straight forward**,
   touching its **4 POLLEN**, front ball just short of the flywheel.
2. Driver Station → **Autonomous** → `TIP AUTO (Red)` or `(Blue)` → **INIT**.
3. Read the checklist. All four lines must be good. Init is unlimited — fix things *here*.
4. **Press ▶ START.** Don't touch the robot.

What you should see, in order:

1. Turret settles, flywheel at speed
2. **Three balls fire** — the HIVE tips
3. **Pause** — about a second, deliberate
4. Turret swings to the CELL that just came up, **fourth ball fires**
5. Robot strafes sideways, intake running
6. Robot strafes back and stops

**Done when:** it tips and parks inside 30 s. Cover the camera and run it again — it should still
strafe out and park.
