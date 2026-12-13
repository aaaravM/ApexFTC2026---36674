# Field guide — run the tests from scratch

For anyone picking this up cold. You do not need to know anything about the code.

**Team 36674 · robot code branch `aarav-experiment` · written 2026-12-13**

---

## Before you start

**You need two people.** One holds the controller. One stands to the side and watches where the
balls land — the person driving cannot see it well enough to judge.

**You need:**
- A charged battery. **Check the voltage on the Driver Station: under 12.5 V, swap it.** A tired
  battery makes the shooter slow and every number you measure will be wrong.
- At least 8 POLLEN (the small yellow balls).
- A tape measure.
- Safety glasses, for both of you.

**Safety:** the shooter throws balls hard. Glasses on. Never put a hand near the big black wheel
when the screen says the flywheel is on — **it keeps spinning for several seconds after you stop
it.**

**Controller setup:** plug gamepad 1 into the Driver Station. Hold **OPTIONS** and press **CROSS**.
The top of the screen should show "User 1". All four tests below use **gamepad 1 only**.

**Button names** are the ones printed on a PS4 controller: CROSS ✕, CIRCLE ◯, SQUARE ▢,
TRIANGLE △. SHARE is the small button left of the touchpad. L1/R1 are the top shoulder buttons,
L2/R2 the triggers underneath. L3 means pushing the left stick in until it clicks.

---

## What "turret straight forward" means

The turret is the part that spins and carries the shooter and the camera. **It has no sensor** —
it has no idea where it is pointing. Whatever direction it is facing when you press INIT, the
robot decides that is "straight ahead" for the whole match.

So before every single test:

1. Look at the robot from above.
2. **Turn the shooter by hand until it points the same way as the front of the robot** — the same
   direction the robot would drive forwards.
3. Eyeball is fine. Within a few degrees.
4. *Then* press INIT.

If you forget, the robot's aim will be off by however much the turret was turned, all session.

---

# TEST 1 · Flower intake (T24)

**About 10 minutes. No field needed — any flat floor.**

### Set up

Put the robot on the floor with **a few loose balls in front of it**, about half a metre away.
Nothing else needed. The HIVE is not involved.

### Start it

Driver Station → the dropdown on the **right** (TeleOp) → **`T24 Flower Intake Test`** →
**INIT** → **▶**

The flower servo is **off** at this point and will not move.

### ⚠ Do this before you press SHARE

**Fold the flower up by hand**, roughly to where you want STOW to be — tucked in, nothing
sticking out.

This matters. The servo has no way of knowing where it currently is. The moment you press SHARE it
drives **hard** to the STOW position in the code. If the arm is somewhere it cannot swing from,
it pushes against the stop and **stalls** — which on a torque servo strips gears or cooks the
motor in seconds.

**If you press SHARE and it strains, grinds, or stops dead: press SHARE again immediately.** That
kills the servo's power instantly. Then fold it closer to STOW by hand and try again.

### Part A — check the four positions

1. **Press SHARE.** The flower goes to **STOW**. The screen shows `STOW`.
2. **Press D-pad RIGHT** to step to the next position. The four cycle:
   `STOW → INTAKE → HOLD → EXTRA → STOW …`
3. For each one, look at the flower:

| Position | Should look like |
|---|---|
| **STOW** | folded fully up and out of the way |
| **INTAKE** | reaching out at the angle that gets into the FLOWER |
| **HOLD** | part way, holding a ball |
| **EXTRA** | a spare angle to try |

4. If one is wrong: **hold D-pad UP** to move it one way, **hold D-pad DOWN** the other. It keeps
   moving while you hold. Let go when it looks right.

### ⚠ If it moves the WRONG WAY when you press D-pad UP

The servo is wired backwards. Fix it here:

5. **Press CIRCLE** repeatedly until the screen setting says **`DIRECTION`**.
6. **Press TRIANGLE.** It now says `REVERSED` instead of `FORWARD`.
7. Try D-pad UP again — it should move the other way now.

### Part B — find the angle that actually works

This is the real point of the test. You are looking for the angle that pulls POLLEN out of a
FLOWER most reliably.

8. **Drive the robot up to a FLOWER** so the flower intake is where it would be in a match.
9. **Press D-pad RIGHT/LEFT until the screen says `INTAKE`.**
10. **Press R1.** Two things happen: the intake starts running, **and the flower moves to the
    angle you have selected.** One button, one experiment.
11. Watch what happens for a few seconds.
12. **Pull R2 if it got a ball. Pull L2 if it did not.** The controller buzzes either way.
13. Do that about ten times.
14. **Now change the angle:** hold **D-pad UP** or **DOWN** to move it, then score ten more.
15. The screen ranks every angle you have tried by how often it worked. **The best one wins.**

### If no single angle works well

16. **Press R3** (click the RIGHT stick in). The screen shows `SWEEP`.
17. **Press R1** to run the intake. The flower now **rocks back and forth** between the angle you
    picked and the next one along, about once a second.
18. Score it the same way with **R2** / **L2**.

Rocking often frees balls that no fixed angle can reach. If sweeping beats every fixed angle,
say so — the match code should sweep too.

19. **Press R3** again to stop sweeping.

### Finish

20. **Press SHARE** to switch the servo off.
21. **📷 PHOTO: the bottom of the screen**, the lines that look like:
    ```
    STOW_POS = 0.260;  INTAKE_POS = 0.630;  HOLD_POS = 0.500;
    ```
    Take it **only if you changed something.** Also tell me the best score and whether sweeping
    beat it.

### You are done when

STOW folds fully clear, INTAKE reaches the floor, and nothing strains at either end.

---

# TEST 2 · RPM for each distance (T22) ← **the important one**

**About 25 minutes. Needs the real field with the HIVE.**

This is the test that makes the robot actually score. Everything else is support.

### What you are doing

The robot has to throw harder when it is further away. This test teaches it how hard, at four
different distances. You stand somewhere, shoot, adjust until the ball goes in, and save.

### Set up

1. **Find the HIVE** — the tall structure in the middle with the tilted boxes on it.
2. **Find the box that is facing UP** on your alliance's side. That is what you shoot into.
3. **Put the robot on the floor facing the HIVE**, about **40 inches away** (just under two floor
   tiles — the tiles are 24 inches each).
4. The robot's **front should point roughly at the HIVE.** It does not have to be exact — the
   turret turns on its own — but if the robot faces completely the wrong way the camera will not
   see anything.
5. **Turn the turret by hand to point straight forward** (see the section near the top).
6. Load 4 balls into the robot.

### Start it

Driver Station → **TeleOp** dropdown → **`T22 Shot Tuner (PIDF + RPM by distance)`** → **INIT**

7. **⚠ Before you press START:** look for the line that says `ALLIANCE`.
   **Press CIRCLE for RED. Press SQUARE for BLUE.** Make sure it shows your colour.
   *(After you press START those buttons do something else, so get it right now.)*
8. Robot still, hands off. **Press ▶ START.**

### Tune this distance

9. **Press CROSS.** The flywheel spins up. You will hear it.
10. **Wait for the controller to buzz.** That means it is aimed and up to speed.
11. **Look at the top line of the screen.** It should say `HIVE` followed by a distance in inches.
    - If it says `NOT SEEN`, the camera cannot see the HIVE. Move the robot so it can, and wait.
12. **Take your hands off the sticks. Do not move the robot.**
13. **Pull R2.** A ball fires.
14. **The second person watches where it lands:**

| What you see | What it means | Press |
|---|---|---|
| Hits the front edge / falls short | not hard enough | **D-pad UP** |
| Sails over the back | too hard | **D-pad DOWN** |
| Goes in cleanly | correct | nothing — go to step 16 |

Each press changes it by 25.

15. **Pull R2 again.** Repeat 13–15 until a ball goes in cleanly. Two in a row is better.
16. **Press D-pad RIGHT.** The controller buzzes and the screen says `SAVED`. That distance is
    now recorded.

### Now do it three more times

17. Move the robot **further back** and repeat steps 9–16. Do these distances:

| Pass | Distance | Tiles back from the HIVE |
|---|---|---|
| 1 | about **40 in** | just under 2 tiles |
| 2 | about **65 in** | just under 3 tiles |
| 3 | about **90 in** | just under 4 tiles |
| 4 | about **110 in** | about 4½ tiles |

Measure roughly with the tape or count floor tiles — **it does not need to be exact.** The robot
reads its own distance off the camera; the tape is only so you spread the four out properly.

**The far ones matter most.** There are already two points saved close together, which is not
enough. The 90 and 110 inch ones are the point of this exercise.

### Finish

18. **📷 PHOTO: the line near the bottom of the screen that starts with `paste:`.**
    It looks like:
    ```
    paste: RPM_TABLE = {{47, 1680}, {66, 2317}, {74, 2335}, {95, 2480}};
    ```
    **This photo is the whole point of the test.** Send it.

### You are done when

You have four or five saved points, and from each distance **four balls out of four go in** while
standing still.

### If it will not go in at any setting

Look at the line that says `SHOT`. If the number there is **above 2400**, you are too far away for
the shooter — move closer. If it says `NO SOLUTION`, same thing.

---

# TEST 3 · Left and right aim (T23)

**About 10 minutes. Do this AFTER test 2, not before.**

Test 2 fixed how *hard* it throws. This fixes whether it throws *straight*.

### Set up

Same as test 2. Robot facing the HIVE at about **65 inches** (just under 3 tiles). Turret straight
forward. 4 balls loaded.

### Start it

Driver Station → **TeleOp** → **`T23 Turret Aim Tuner (shoots)`** → **INIT**

1. **⚠ Press CIRCLE for RED or SQUARE for BLUE** before starting. Check the `ALLIANCE` line.
2. **Press ▶ START.**
3. **Press CROSS.** Flywheel on. Wait for the buzz.
4. Hands off the sticks.

### Tune it

5. **Pull R2.** A ball fires.
6. **Stand behind the robot and look along the line of the shot:**

| Where it lands | Press |
|---|---|
| To the **RIGHT** of the middle | **D-pad LEFT** |
| To the **LEFT** of the middle | **D-pad RIGHT** |
| Dead centre | nothing — go to step 8 |

Each press moves the aim half a degree.

7. **Pull R2 again.** Repeat until balls land in the middle.
8. **Press D-pad UP.** The controller buzzes — the offset is saved for this distance.
9. Move to about **40 inches** and repeat 5–8. Then about **100 inches**.

### Finish

10. **📷 PHOTO: the line near the bottom showing the saved offsets.**

### You are done when

Balls land in the middle of the box at every distance, not off one side.

---

# TEST 4 · Driving and controls (APEX TeleOp)

**About 15 minutes. Needs open floor, and the HIVE for the shooting part.**

### Set up

Robot on open floor. **Turret straight forward.** Both controllers plugged in:
- Gamepad 1: hold **OPTIONS**, press **CROSS**
- Gamepad 2: hold **OPTIONS**, press **CIRCLE**

Driver Station → **TeleOp** → **`APEX TeleOp (auto-aim)`** → **INIT**

1. **⚠ Press CIRCLE for RED or SQUARE for BLUE.** Check the `ALLIANCE` line.
2. **Press ▶ START.**

### Check every control once

**Gamepad 1 — the person who drives:**

| Press | You should see | ☐ |
|---|---|---|
| Left stick | robot drives and slides sideways | ☐ |
| Right stick | robot spins | ☐ |
| **R2** | intake starts. Press again, stops | ☐ |
| **L2** | intake runs backwards. Press again, stops | ☐ |
| **hold R1** | belt carries balls up; stops when you let go | ☐ |
| **hold L1** | belt runs backwards | ☐ |
| **D-pad LEFT** | flower goes DOWN. Screen `FLOWER` says INTAKE | ☐ |
| **D-pad RIGHT** | flower goes UP. Screen says STOW | ☐ |
| **CROSS** | flower goes half way. Screen says HOLD | ☐ |
| **TRIANGLE** | slow mode on, controller buzzes | ☐ |
| **CIRCLE** | intake and belt both stop | ☐ |
| **SQUARE** | screen `DRIVE` flips between robot and FIELD | ☐ |
| **SHARE** | controller buzzes | ☐ |

**Gamepad 2 — the person who shoots:**

| Press | You should see | ☐ |
|---|---|---|
| **CROSS** | flywheel spins up | ☐ |
| **TOUCHPAD** | flywheel stops, but the turret keeps following the HIVE | ☐ |
| **R2** (aimed, loaded) | fires — the controller went green and buzzed first | ☐ |
| **SQUARE** | turret forgets the target and starts hunting for it | ☐ |
| **TRIANGLE** | screen `MOVING` flips lead ON / OFF | ☐ |
| **D-pad UP/DOWN** | screen `TRIMS` rpm number changes | ☐ |
| **D-pad LEFT/RIGHT** | screen `TRIMS` aim number changes | ☐ |
| **Right stick** | turret turns by hand | ☐ |
| **L3** | screen `TRIMS` flips ACCURATE / FAST | ☐ |
| **CIRCLE** | everything stops, gamepad 1 buzzes three times | ☐ |

**Keep it on ACCURATE.** FAST fires all four balls without letting the wheel recover, and they miss.

### Check it drives straight

11. Open floor, nothing in the way.
12. Push the **left stick straight forward** and hold it. **Take your right hand off the right
    stick completely.**
13. Let the robot cross the whole field.
14. **Look at the `HOLD` line on the screen:**

| It says | Meaning |
|---|---|
| `+12.3 deg err +0.4 deg` | working — it is holding a straight line |
| `off (driver turning, or parked)` | your right stick is not sitting at zero — **say so** |
| `OFF -- PINPOINT FAULT` | a sensor is unplugged — **say so** |

The robot should finish within a few inches of straight.

### One free check

15. Look at the line that says **`Vel frame`**.
16. Drive around for about ten seconds, and make sure you **turn the robot sideways** at some
    point — not just straight back and forth.
17. Look at `Vel frame` again.

| It says | Do |
|---|---|
| `FIELD-relative ... constant says FIELD` | nothing, all good |
| `undetermined (12/40 samples)` | drive more, **and turn the robot** |
| **`MISMATCH`** | **📷 PHOTO IT and report it.** This one matters. |

---

# TEST 5 · The autonomous

**About 15 minutes. Needs the real field.**

### Set up — this has to be exact

1. Find your alliance's **LOADING ZONE** — the taped rectangle in front of your driver station.
2. **Put the robot inside it, with its back flat against the wall.** Touching the wall.
3. **Point the robot forwards**, the same way it would start a match.
4. **Turn the turret by hand so it points straight forward**, same direction as the robot's front.
5. **Put 4 POLLEN in the robot** so the front one is sitting just short of the big black wheel —
   close but not touching.
6. Make sure the balls are **touching the robot**.

### Start it

Driver Station → the dropdown on the **left** (Autonomous) → **`TIP AUTO (Red)`** or
**`TIP AUTO (Blue)`** → **INIT**

7. **Read the four lines on the screen.** All four must look right:

| Line | Good |
|---|---|
| `1 turret straight forward` | shows an angle near 0 |
| `2 4 POLLEN pre-loaded` | just a reminder — check it yourself |
| `3 HIVE seen` | **YES** and a distance |
| `4 flywheel` | a number, and READY |

If line 3 says NO, the camera cannot see the HIVE. **Fix it now** — you have unlimited time at
INIT, and none after START.

8. **Stand back. Press ▶ START. Do not touch anything.**

### What should happen, in this order

1. The turret makes small adjustments
2. **Three balls fire** — the HIVE tips over
3. **A pause of about a second** — this is deliberate, do not panic
4. The turret swings to the box that just came up, and **a fourth ball fires**
5. The robot **slides sideways** with the intake running
6. The robot **slides back** and stops

The whole thing takes about 10 seconds of the 30.

### You are done when

It tips the HIVE and ends up parked, inside 30 seconds.

**Then run it once more with the camera covered** (a bit of tape or your hand at INIT). It should
still slide out and park. That proves it cannot get stuck doing nothing.

---

# What to send back

1. **📷 The `paste:` line from TEST 2.** This is the most important one.
2. **📷 The offsets line from TEST 3.**
3. **📷 The flower positions from TEST 1** — only if you changed them.
4. **📷 The `Vel frame` line** — only if it said MISMATCH.
5. Anything on screen you did not expect, especially a line starting with `!!`.
