# Where we are, and what's left

Updated 2026-12-13, branch `aarav-experiment`. Read this one first — it supersedes the "do these
in order" list in [08-TEST-SESSION.md](08-TEST-SESSION.md) now that two of those steps are done.

---

## Measured on the robot so far

| | Value | How |
|---|---|---|
| Servo directions | both reversed, correct | **T14** — each servo alone turns the ring the same way |
| `KS` (stiction floor) | **0.173** | **T16** stage 1, eight ramps, four positions, both directions |
| Turret rate | **3.21 rad/s** (184°/s) | **T16** stage 2, 92° from a 0.50 s burst |
| Gear reduction | **2.5:1** (26 → 65 teeth) | counted |
| Flywheel ceiling | 2919 rpm | **T13** stage 2 |

The `KS` reading mattered more than it looked. All eight were above the 0.129 that was in the
code, and at 0.129 the turret **stalls at 1.85° of aim error** and can never reach the 1.0° fire
band — READY would never have lit, all match. Spread was 0.029 across the ring, so the ring is
mechanically even.

---

## Still to measure — three things

### 1 · `T22 Shot Tuner` — RPM by distance  ⟵ **the big one**

This is what takes you from "it mostly goes in" to "it goes in". One person, gamepad 1.

1. Fresh battery, balls loaded, **robot square to the HIVE at about 40 in**.
2. **CROSS** — auto-aim and flywheel on. Wait for the controller to buzz.
3. Check the top line says `HIVE` with a distance. **Stand completely still.**
4. **R2** fires.
5. Short → **D-pad UP** (+25). Long → **D-pad DOWN** (−25). Fire again.
6. When it goes in: **D-pad RIGHT** saves it. The pad buzzes.
7. Move back and repeat at roughly **60, 80, 100 in**.

At the end, photograph the line beginning **`paste:`** — that is the whole table as Java.

> The physics now includes air drag, so the first shot at each distance should land within an inch
> or two. If you're off by hundreds of rpm, stop and say so — something else is wrong.

### 2 · `T23 Turret Aim Tuner` — left/right offset

Same idea sideways. **D-pad LEFT/RIGHT** nudges the aim 0.5°, **D-pad UP** saves it for that
distance. Two or three points is plenty. The shooter doesn't point exactly where the camera points,
and the error changes with range.

### 3 · The velocity frame — free, no OpMode

In **APEX TeleOp**, read the **`Vel frame`** line on the INIT screen. Then drive around for a few
seconds **with the chassis turned 25–155° from where you started**, and look again.

| It says | Do |
|---|---|
| `FIELD-relative ... constant says FIELD` | nothing, it's right |
| `undetermined (12/40 samples)` | drive more, **turned** — at heading 0 the test can't tell |
| `MISMATCH` | **tell me.** Every moving shot is leading the wrong way on one axis |

---

## Two tape measurements worth more than any test

**Which way round is the CELL opening?** It's 20 × 14 in. If the **14 in** dimension lies in the
plane of your shot, your usable range at the 62° hood is **28–76 in**. If the **20 in** dimension
does, it's **28–100 in**. Same robot, very different game.

**Floor distance from the muzzle to the upward CELL at the auto start pose.** The code's
`Hive.NOMINAL_FIELD_X/Y` says 23.2 in, and the auto's whole shape depends on it. But the manual
says the HIVE is a single central structure, which on a 144 in field would put it near the middle —
so either the Pedro frame is offset or that constant is wrong.

---

## TeleOp playbook

Two drivers. **Gamepad 1 drives everywhere and runs the intake. Gamepad 2 does all the shooting.**
Button names are what's printed on a PS4 pad, and the code reads the matching field.

### Gamepad 1 — DRIVER

| Control | Does |
|---|---|
| Left stick | drive and strafe |
| Right stick | turn |
| **R2** click | intake IN on/off |
| **L2** click | intake OUT on/off |
| **R1** hold | belt up |
| **L1** hold | belt back (un-jam) |
| **TRIANGLE** | slow mode |
| D-pad up/down | slow-mode speed ±5% |
| **CIRCLE** | stop intake + belt, **and cancel the gunner's armed shot** |
| **SQUARE** | robot- ↔ field-centric |
| **SHARE** | field-centric: "the way I face now is forward" |

**Let go of the turn stick and the robot holds its heading.** Touch it and it hands the axis back.
The screen's `HOLD` line says which. If it says `PINPOINT FAULT`, the hold is off and the robot
will veer.

R1 and L1 are **holds, not toggles**, on both pads — so they can't be left on by accident and the
two drivers can't fight over them.

### Gamepad 2 — GUNNER

| Control | Does |
|---|---|
| **CROSS** | auto-aim + flywheel on/off |
| **R2** tap | **SHOOT ALL.** Waits for READY, gives up after 2.5 s with three buzzes |
| **L2 + R2** | shoot NOW, skip the aim check |
| **CIRCLE** | stop everything (also stops the driver's intake — their pad buzzes 3×) |
| **SQUARE** | forget the target, look again |
| **TRIANGLE** | moving-shot lead on/off |
| D-pad up/down | farther / shorter — RPM ±25 |
| D-pad left/right | aim trim |
| Right stick | turret by hand (**auto-aim must be ON**) |
| **R1 / L1** hold | belt up / back |
| **L3** stick click | **ACCURATE ↔ FAST** burst |
| **SHARE** | RPM table page |

### The controller light

| Colour | Meaning |
|---|---|
| blue | auto-aim off |
| red | no target |
| orange | tracking, not ready |
| **green** | **READY — pull R2** |
| purple | shooting |

It also buzzes once the moment READY arrives, so the gunner needn't watch the screen.

### How to actually play

**ACCURATE is the default and should stay there.** Each ball waits for the wheel to come back to
speed — which costs about 60–80 ms per ball, so four balls still leave in about a second. FAST
(L3) sends them non-stop; use it only to empty the robot in the last seconds, or to clear a jam.
FAST was the default until 11 December and is why four balls scored two.

**Strafe across the HIVE rather than charging at it.** Driving toward it changes the distance
continuously, which moves the required RPM at up to 420 rpm/s and the wheel can't track that.
Moving *across* keeps the distance roughly constant, so only the aim has to lead — and that now
works up to about 60 in/s with 1–2 in of miss.

**Tips are the ranking metric**, not just 20 points each: 4 TIPS earns a ranking point, 7 earns
two (manual Table 10-3). Plan the match around total tips.

---

## What the auto does now

`TIP AUTO (Red)` / `TIP AUTO (Blue)`. Robot in the parking zone, **back flat to the wall, turret
straight forward**, touching its 4 pre-loaded POLLEN.

| Phase | |
|---|---|
| 1 | Strafe 22 in clear of the HIVE — **LEAVE banked first** |
| 2 | Fire **3** POLLEN to tip (field setup stages 3 NECTAR in the CELL, so 3 finishes it) |
| 3 | **Pause 0.9 s** — launching at a tipping HIVE can void the tip (manual 10.5.1) |
| 4 | Re-acquire and put the **spare** in the CELL that just came up |
| 5 | Park with the intake running, so TELEOP starts loaded |

**It drives before it shoots.** That's deliberate: at the 62° hood the ball is still *climbing*
when it reaches the CELL from the start pose. From the clear pose it arrives 34° descending.

**There is no second tip in auto, and that is not a bug.** You have one HIVE (manual 9.2), and the
CELL that comes up after a tip comes up **empty** — the NECTAR that made the first tip cheap went
to the floor with it. A second tip needs the full count from a robot with one POLLEN left, under
G407's limit of 4 carried at a time. That's two collection trips in the 20 seconds remaining.

Worst case 17.2 s of 30, typical 8.2 s. Every phase races a timer and LEAVE is banked first, so
**8 points are close to guaranteed even if the camera never sees anything.**
