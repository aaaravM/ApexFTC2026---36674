package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.Feeder;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.TreeMap;

/**
 * T24 -- FLOWER INTAKE TEST. Finds the best servo angles for the flower intake
 * (torque servo "flower", Control Hub servo port 0, POSITION mode).
 *
 * <p>There are 4 spots (STOW, INTAKE, HOLD, EXTRA). Pick one, move it until it looks right, then
 * drive at balls with the intake on and score each try with R2 (got it) / L2 (missed). The screen
 * ranks the angles by how often they picked a ball up, and prints the lines to paste into
 * {@link RobotConstants.Flower}.
 *
 * <h2>Gamepad 1 (PS4)</h2>
 * <pre>
 *   Share         servo ON / OFF (starts OFF so it does not jump at INIT)
 *   D-pad L/R     pick a spot (the servo goes there)
 *   D-pad up/dn   move that spot by STEP (hold to keep moving)
 *   Cross         jump back to the last spot (test the flip between two spots)
 *   Circle        pick a setting      Triangle / Square   change it up / down
 *   R2            ball picked up  (scores this angle)
 *   L2            missed          (scores this angle)
 *   L3            clear the scores
 *   R1            intake on/off   L1 (hold) intake backward
 *   Sticks        drive at half speed
 * </pre>
 */
@TeleOp(name = "T24 Flower Intake Test", group = "Test")
public class T24_FlowerIntakeTest extends OpMode {

    private static final double DRIVE_SCALE = 0.5;
    private static final String[] SPOTS = {"STOW", "INTAKE", "HOLD", "EXTRA"};
    private static final String[] SETTINGS = {
            "STEP", "MOVE SPEED", "INTAKE POWER", "TRANSFER %", "RANGE", "DIRECTION"};
    private static final double[] STEPS = {0.002, 0.005, 0.01, 0.02, 0.05};
    private static final double[] SPEEDS = {0, 30, 60, 120, 240};   // deg/s, 0 = fastest
    private static final double LOG_BUCKET = 0.005;                  // scores grouped to 0.005

    private List<LynxModule> hubs;
    private MecanumDrive drive;
    private Shooter shooter;
    private Feeder feeder;
    private Servo flower;
    private ServoImplEx flowerEx;     // null if the SDK gave us a plain Servo
    /** Used instead when "flower" is configured as a Continuous Rotation servo: then it spins, and the spots are powers. */
    private CRServo flowerCr;
    private boolean cr = false;
    private static final String[] CR_SPOTS = {"FAST", "MEDIUM", "SLOW", "BACKWARD"};
    private static final double[] CR_STEPS = {0.01, 0.02, 0.05, 0.10, 0.20};
    private DcMotorEx intakeMotor;    // current readout only
    private final Gamepad prev = new Gamepad();

    private final double[] spots = new double[4];
    // STOW (index 0), NOT INTAKE. Pressing SHARE commands this position immediately, and a
    // torque servo given a position it cannot reach drives into the stop and stalls. STOW is the
    // folded, safe one, so it is the only sane thing to wake up at.
    private int spot = 0, lastSpot = 1;

    /** R3: while the intake runs, rock the flower between this spot and the next one. */
    private boolean sweep = false;
    private double sweepPhaseSec = 0;
    private boolean servoOn = false;
    private double commanded = Double.NaN;   // what the servo is being told right now
    private int setting = 0, stepIdx = 2, speedIdx = 0;

    private boolean intakeOn = false;
    private final boolean[] r2 = new boolean[1], l2 = new boolean[1];

    private long dpadHeldSince = -1, lastRepeat = -1, lastLoopNano = -1;
    private long lastAmpsNano = -1;
    private double intakeAmps;

    /** Bucket -> {picked up, tries}. */
    private final TreeMap<Long, int[]> scores = new TreeMap<>();
    private String lastScore = "";

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        drive = new MecanumDrive(hardwareMap);
        shooter = new Shooter(hardwareMap);
        feeder = new Feeder(hardwareMap, shooter);
        intakeMotor = hardwareMap.tryGet(DcMotorEx.class, RobotConstants.Names.INTAKE);

        flower = hardwareMap.tryGet(Servo.class, RobotConstants.Names.FLOWER);
        if (flower instanceof ServoImplEx) flowerEx = (ServoImplEx) flower;
        if (flower == null) {
            flowerCr = hardwareMap.tryGet(CRServo.class, RobotConstants.Names.FLOWER);
            cr = flowerCr != null;
        }

        if (cr) {
            spots[0] = RobotConstants.Flower.FAST_POWER;
            spots[1] = RobotConstants.Flower.MEDIUM_POWER;
            spots[2] = RobotConstants.Flower.SLOW_POWER;
            spots[3] = RobotConstants.Flower.BACKWARD_POWER;
            spot = 0;
            lastSpot = 1;
            flowerCr.setDirection(RobotConstants.Flower.REVERSED
                    ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            flowerCr.setPower(0);
        } else {
            spots[0] = RobotConstants.Flower.STOW_POS;
            spots[1] = RobotConstants.Flower.INTAKE_POS;
            spots[2] = RobotConstants.Flower.HOLD_POS;
            spots[3] = RobotConstants.Flower.EXTRA_POS;
        }
        for (int i = 0; i < SPEEDS.length; i++)
            if (SPEEDS[i] == RobotConstants.Flower.MOVE_DEG_PER_SEC) speedIdx = i;

        if (flower != null) {
            applyRangeAndDirection();
            if (flowerEx != null) flowerEx.setPwmDisable();   // limp until Share
        }

        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
        telemetry.setMsTransmissionInterval(100);
        telemetry.addLine("T24 FLOWER INTAKE TEST. Press START.");
        if (flower == null && !cr) {
            telemetry.addLine("!! No servo named 'flower' in the robot config.");
            telemetry.addLine("   Add it: Control Hub > Servos > port 0 > type Servo, name flower");
        } else {
            telemetry.addLine(cr ? "'flower' is a CONTINUOUS servo: it SPINS, spots are powers."
                                 : "'flower' is a POSITION servo: spots are angles.");
            telemetry.addLine("The servo stays OFF until you press SHARE.");
        }
        telemetry.update();
    }

    private void applyRangeAndDirection() {
        if (flowerEx != null) {
            flowerEx.setPwmRange(RobotConstants.Flower.WIDE_RANGE
                    ? new PwmControl.PwmRange(500, 2500)
                    : new PwmControl.PwmRange(600, 2400));
        }
        flower.setDirection(RobotConstants.Flower.REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
    }

    /** Rough degrees across the servo's whole travel: ~300 with the wide pulse, ~270 normal. */
    private static double rangeDeg() { return RobotConstants.Flower.WIDE_RANGE ? 300 : 270; }

    private static double deg(double pos) { return pos * rangeDeg(); }

    private static boolean click(float trigger, boolean[] held) {
        if (!held[0] && trigger > 0.5) { held[0] = true; return true; }
        if (held[0] && trigger < 0.2) held[0] = false;
        return false;
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        long now = System.nanoTime();
        double dt = lastLoopNano < 0 ? 0 : (now - lastLoopNano) / 1e9;
        lastLoopNano = now;

        buttons(now);

        drive.driveRobotCentric(
                MecanumDrive.shapeStick(-gamepad1.left_stick_y) * DRIVE_SCALE,
                MecanumDrive.shapeStick(-gamepad1.left_stick_x) * DRIVE_SCALE,
                MecanumDrive.shapeStick(-gamepad1.right_stick_x) * DRIVE_SCALE);

        // Intake + transfer, same rule as the APEX TeleOp (transfer slower while intaking).
        double intake = 0, transfer = 0;
        if (gamepad1.left_bumper) {
            intake = -Intake.MAIN_POWER;
            transfer = -RobotConstants.Feed.TRANSFER_WITH_INTAKE_POWER;
        } else if (intakeOn) {
            intake = Intake.MAIN_POWER;
            transfer = RobotConstants.Feed.TRANSFER_WITH_INTAKE_POWER;
        }
        feeder.manualIntake(intake);
        feeder.manualTransfer(transfer);
        feeder.update();
        shooter.idle();
        shooter.update();

        moveServo(dt);
        screen(now);
        prev.copy(gamepad1);
    }

    private void buttons(long now) {
        // Servo on/off
        if (gamepad1.back && !prev.back && cr) {
            servoOn = !servoOn;
        } else if (gamepad1.back && !prev.back && flower != null) {
            servoOn = !servoOn;
            if (servoOn) {
                // WAKE UP AT STOW, ALWAYS.
                //
                // A position servo has no feedback out, so the instant PWM is enabled it drives
                // hard to whatever position it is given, from wherever it physically happens to
                // be. If that position is past a mechanical stop it stalls there, which on a
                // torque servo means stripped gears or a cooked motor within seconds.
                //
                // STOW is the folded, safe position by definition, so that is where it wakes.
                // Fold the flower roughly to STOW by hand FIRST and the jump is small.
                spot = 0;
                lastSpot = 1;
                if (flowerEx != null) flowerEx.setPwmEnable();
                commanded = spots[0];
                flower.setPosition(commanded);
            } else if (flowerEx != null) {
                flowerEx.setPwmDisable();         // instant kill: this is the panic button
            }
        }

        // Pick a spot
        if (gamepad1.dpad_right && !prev.dpad_right) goTo((spot + 1) % SPOTS.length);
        if (gamepad1.dpad_left && !prev.dpad_left) goTo((spot + SPOTS.length - 1) % SPOTS.length);
        if (gamepad1.a && !prev.a) goTo(lastSpot);

        // Move this spot: one step per press, then keeps going while held
        boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
        int dir = 0;
        if (up != down) {
            boolean fresh = (up && !prev.dpad_up) || (down && !prev.dpad_down);
            if (fresh) {
                dpadHeldSince = now;
                lastRepeat = now;
                dir = up ? 1 : -1;
            } else if (now - dpadHeldSince > 400_000_000L && now - lastRepeat > 80_000_000L) {
                lastRepeat = now;
                dir = up ? 1 : -1;
            }
        }
        if (dir != 0) {
            spots[spot] = cr
                    ? Math.max(-1, Math.min(1, round3(spots[spot] + dir * CR_STEPS[stepIdx])))
                    : Math.max(0, Math.min(1, round3(spots[spot] + dir * STEPS[stepIdx])));
        }

        // Settings
        if (gamepad1.b && !prev.b) setting = (setting + 1) % SETTINGS.length;
        int ch = (gamepad1.y && !prev.y) ? 1 : (gamepad1.x && !prev.x) ? -1 : 0;
        if (ch != 0) changeSetting(ch);

        // Scoring
        if (click(gamepad1.right_trigger, r2)) score(true);
        if (click(gamepad1.left_trigger, l2)) score(false);
        if (gamepad1.left_stick_button && !prev.left_stick_button) { scores.clear(); lastScore = "cleared"; }

        // Intake. R1 also sends the flower to the spot being tested, so one button is the whole
        // experiment: "run the intake with the flower HERE".
        if (gamepad1.right_bumper && !prev.right_bumper) {
            intakeOn = !intakeOn;
            if (intakeOn && !cr && flower != null && servoOn) goTo(spot);
        }

        // R3: sweep. Rocking the flower while the intake runs frees balls that a fixed angle
        // cannot reach -- usually the better answer when no single angle scores well.
        if (gamepad1.right_stick_button && !prev.right_stick_button) {
            sweep = !sweep;
            sweepPhaseSec = 0;
        }
    }

    private void goTo(int s) {
        if (s == spot) return;
        lastSpot = spot;
        spot = s;
    }

    private void changeSetting(int ch) {
        switch (setting) {
            case 0: stepIdx = Math.max(0, Math.min(STEPS.length - 1, stepIdx + ch)); break;
            case 1:
                speedIdx = Math.max(0, Math.min(SPEEDS.length - 1, speedIdx + ch));
                RobotConstants.Flower.MOVE_DEG_PER_SEC = SPEEDS[speedIdx];
                break;
            case 2: Intake.MAIN_POWER = clipPower(Intake.MAIN_POWER + ch * 0.05); break;
            case 3: RobotConstants.Feed.TRANSFER_WITH_INTAKE_POWER =
                    clipPower(RobotConstants.Feed.TRANSFER_WITH_INTAKE_POWER + ch * 0.05); break;
            case 4:
                if (cr) break;   // a spinning servo has no angle range
                RobotConstants.Flower.WIDE_RANGE = !RobotConstants.Flower.WIDE_RANGE;
                if (flower != null) applyRangeAndDirection();
                break;
            default:
                RobotConstants.Flower.REVERSED = !RobotConstants.Flower.REVERSED;
                if (flower != null) applyRangeAndDirection();
                if (cr) flowerCr.setDirection(RobotConstants.Flower.REVERSED
                        ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
                break;
        }
    }

    private void score(boolean got) {
        double pos = (cr || Double.isNaN(commanded)) ? spots[spot] : commanded;
        long key = Math.round(pos / LOG_BUCKET);
        int[] s = scores.get(key);
        if (s == null) { s = new int[2]; scores.put(key, s); }
        if (got) s[0]++;
        s[1]++;
        lastScore = String.format("%s at %s", got ? "GOT IT" : "MISSED", label(key * LOG_BUCKET));
        gamepad1.rumble(got ? 150 : 400);
    }

    /** "0.620  186 deg" for a position servo, "power +0.60" for a spinning one. */
    private String label(double v) {
        return cr ? String.format("power %+.2f", v) : String.format("%.3f %4.0f deg", v, deg(v));
    }

    /** Moves the servo toward the chosen spot, at MOVE SPEED (or straight there if 0). */
    private void moveServo(double dt) {
        if (cr) {
            flowerCr.setPower(servoOn ? spots[spot] : 0);
            return;
        }
        if (flower == null || !servoOn) return;

        // SWEEP: while the intake runs, rock between this spot and the next one. The period is in
        // SECONDS, deliberately -- a constant used as an angular frequency here would give a
        // period nobody expects and the servo would crawl.
        double target = spots[spot];
        if (sweep && intakeOn) {
            sweepPhaseSec += dt;
            double period = RobotConstants.Flower.SWEEP_PERIOD_SEC;
            if (period > 0.05) {
                double other = spots[(spot + 1) % SPOTS.length];
                double f = 0.5 - 0.5 * Math.cos(2 * Math.PI * sweepPhaseSec / period);
                target = spots[spot] + f * (other - spots[spot]);
            }
        } else {
            sweepPhaseSec = 0;
        }
        double speed = RobotConstants.Flower.MOVE_DEG_PER_SEC;
        if (speed <= 0 || Double.isNaN(commanded)) {
            commanded = target;
        } else {
            double maxStep = speed / rangeDeg() * dt;
            double err = target - commanded;
            commanded += Math.max(-maxStep, Math.min(maxStep, err));
        }
        flower.setPosition(commanded);
    }

    private static double clipPower(double v) { return Math.round(Math.max(0.05, Math.min(1.0, v)) * 100) / 100.0; }

    private static double round3(double v) { return Math.round(v * 1000) / 1000.0; }

    private String settingValue(int i) {
        switch (i) {
            case 0: return cr ? String.format("power %.2f", CR_STEPS[stepIdx])
                              : String.format("%.3f  (%.1f deg)", STEPS[stepIdx], deg(STEPS[stepIdx]));
            case 1: return cr ? "(only for a position servo)"
                    : SPEEDS[speedIdx] == 0 ? "fastest" : String.format("%.0f deg/s", SPEEDS[speedIdx]);
            case 2: return String.format("%.0f%%", Intake.MAIN_POWER * 100);
            case 3: return String.format("%.0f%% (while intaking)", RobotConstants.Feed.TRANSFER_WITH_INTAKE_POWER * 100);
            case 4: if (cr) return "(only for a position servo)";
                    return RobotConstants.Flower.WIDE_RANGE ? "WIDE (500-2500us, ~300 deg)" : "NORMAL (600-2400us, ~270 deg)";
            default: return RobotConstants.Flower.REVERSED ? "REVERSED" : "FORWARD";
        }
    }

    private void screen(long now) {
        if (flower == null && !cr) {
            telemetry.addLine("!! No servo named 'flower' in the robot config.");
            telemetry.addLine("   Control Hub > Servos > port 0 > type Servo, name flower");
        } else if (cr) {
            telemetry.addLine(servoOn
                    ? String.format("FLOWER (spinning servo)  ON  power %+.2f", spots[spot])
                    : "FLOWER (spinning servo)  OFF  -> press SHARE to spin");
        } else if (!servoOn) {
            telemetry.addLine("FLOWER SERVO  OFF (limp)   -> press SHARE to turn on");
        } else {
            boolean moving = Math.abs(commanded - spots[spot]) > 1e-4;
            telemetry.addData("FLOWER SERVO", "ON  %.3f  (%.0f deg)%s", commanded, deg(commanded),
                    moving ? String.format("  moving -> %.3f", spots[spot]) : "");
        }
        String[] names = cr ? CR_SPOTS : SPOTS;
        telemetry.addLine(cr ? "--- SPEEDS (D-pad L/R pick, up/down change, CROSS = last) ---"
                             : "--- SPOTS (D-pad L/R pick, up/down move, CROSS = last) ---");
        for (int i = 0; i < names.length; i++) {
            telemetry.addLine(String.format("%s %-8s %s", i == spot ? ">>" : "  ", names[i], label(spots[i])));
        }

        // Intake readout: a jam shows as high current
        if (lastAmpsNano < 0 || now - lastAmpsNano > 250_000_000L) {
            intakeAmps = intakeMotor != null ? intakeMotor.getCurrent(CurrentUnit.AMPS) : 0;
            lastAmpsNano = now;
        }
        telemetry.addData("INTAKE", "%s%s", gamepad1.left_bumper ? "BACKWARD" : intakeOn ? "IN" : "off (R1)",
                intakeMotor != null ? String.format("   %.1f A", intakeAmps) : "");

        telemetry.addLine("--- SETTINGS (CIRCLE pick, TRIANGLE/SQUARE change) ---");
        for (int i = 0; i < SETTINGS.length; i++) {
            telemetry.addLine(String.format("%s %-12s %s", i == setting ? ">>" : "  ", SETTINGS[i], settingValue(i)));
        }

        telemetry.addLine("--- SCORES (R2 got it, L2 missed, L3 clear) best first ---");
        if (!lastScore.isEmpty()) telemetry.addLine("last: " + lastScore);
        List<Map.Entry<Long, int[]>> ranked = new ArrayList<>(scores.entrySet());
        ranked.sort((a, b) -> {
            double ra = a.getValue()[0] / (double) a.getValue()[1];
            double rb = b.getValue()[0] / (double) b.getValue()[1];
            if (ra != rb) return Double.compare(rb, ra);
            return Integer.compare(b.getValue()[1], a.getValue()[1]);   // more tries = more sure
        });
        int shown = 0;
        for (Map.Entry<Long, int[]> e : ranked) {
            if (shown++ == 5) break;
            int[] s = e.getValue();
            double pos = e.getKey() * LOG_BUCKET;
            telemetry.addLine(String.format("  %-16s  %2d/%-2d  %3.0f%%", label(pos), s[0], s[1],
                    100.0 * s[0] / s[1]));
        }
        if (scores.isEmpty()) telemetry.addLine("  (no tries yet: aim for 5+ tries per setting)");

        telemetry.addLine("--- PASTE into RobotConstants.Flower ---");
        if (cr) {
            telemetry.addLine(String.format("FAST_POWER=%.2f MEDIUM_POWER=%.2f", spots[0], spots[1]));
            telemetry.addLine(String.format("SLOW_POWER=%.2f BACKWARD_POWER=%.2f", spots[2], spots[3]));
            telemetry.addLine(String.format("REVERSED=%b", RobotConstants.Flower.REVERSED));
            telemetry.addLine("Want ANGLES instead? Set the servo to position mode + config type Servo.");
        } else {
            telemetry.addLine(String.format("STOW_POS=%.3f INTAKE_POS=%.3f", spots[0], spots[1]));
            telemetry.addLine(String.format("HOLD_POS=%.3f EXTRA_POS=%.3f", spots[2], spots[3]));
            telemetry.addLine(String.format("WIDE_RANGE=%b REVERSED=%b MOVE_DEG_PER_SEC=%.0f",
                    RobotConstants.Flower.WIDE_RANGE, RobotConstants.Flower.REVERSED,
                    RobotConstants.Flower.MOVE_DEG_PER_SEC));
            telemetry.addLine("Servo humming while still = pushing on something. Back off a step.");
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        drive.stop();
        feeder.manualIntake(0);
        feeder.manualTransfer(0);
        shooter.stop();
        if (flowerEx != null) flowerEx.setPwmDisable();
        if (flowerCr != null) flowerCr.setPower(0);
    }
}
