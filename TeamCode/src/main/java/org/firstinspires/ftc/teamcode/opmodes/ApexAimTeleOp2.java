package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.AimController;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.BallSorter;
import org.firstinspires.ftc.teamcode.subsystems.Feeder;
import org.firstinspires.ftc.teamcode.subsystems.Flower;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.Odometry;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.BallType;
import org.firstinspires.ftc.teamcode.util.Ballistics;
import org.firstinspires.ftc.teamcode.util.ShotTable;
import org.firstinspires.ftc.teamcode.vision.BiobuzzTags;
import org.firstinspires.ftc.teamcode.vision.HiveTracker;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.List;

/**
 * APEX MATCH TELEOP 2.0 -- DRIVER PRACTICE BUILD, not the committed match OpMode.
 *
 * <p>A copy of "APEX TeleOp (auto-aim)" with ONE change: the turret power ceiling is raised
 * from 0.35 to {@link #TURRET_CAP} = 0.55 for the duration of this OpMode. Everything else --
 * every button, every subsystem, the aim and the shot -- is identical, so a difference you see
 * between the two is the ceiling and nothing else.
 *
 * <p>Drive it hard. The ceiling is the number that decides whether the turret can hold its aim
 * while the chassis spins; at 0.35 it tops out at 74.6 deg/s and a fast spin leaves it behind.
 * Watch for the turret losing the HIVE during quick turns, and for any new overshoot or
 * hunting when it settles -- a faster slew has more to stop.
 *
 * <p>The committed TeleOp is untouched and still on the robot. If 0.55 is worse, use that one.
 *
 * <h2>Gamepad 1 = DRIVER (drive + intake)</h2>
 * <pre>
 *   Left stick      drive / strafe          Right stick   turn
 *   RT  (click)     intake IN   on/off      LT (click)    intake OUT (reverse) on/off
 *   RB  (click)     transfer    on/off      LB (hold)     transfer backward (un-jam)
 *   Y   (click)     SLOW MODE   on/off      D-pad up/dn   slow-mode speed +/- 5%
 *   B               intake + transfer OFF   X             robot- / field-centric
 *   Back            field-centric: "the way I face now is forward"
 * </pre>
 * The transfer is INDEPENDENT of the intake: RB gives the same power whether or not the intake
 * is running. (It used to drop to Feed.TRANSFER_WITH_INTAKE_POWER whenever the intake came on,
 * so the same press did two different things.)
 *
 * <h2>Gamepad 2 = GUNNER (shooting)</h2>
 * <pre>
 *   RT  (tap)       SHOOT ALL BALLS (waits for READY, then bursts them all in)
 *   LT + RT         shoot NOW, skip the aim check
 *   A               auto-aim + flywheel on/off      B   STOP everything
 *   X               forget target, look again       Y   moving-shot lead on/off
 *   D-pad up/down   farther / shorter (RPM +/-25)   D-pad left/right  aim trim
 *   Right stick     turn turret by hand             RB (click) transfer PULSE 0.2 s
 *   LB  (hold)      transfer backward               L-stick CLICK  ACCURATE / FAST burst
 *   Back            RPM TABLE page (teach RPM per distance)
 *   Touchpad        SHOOTER on/off (flywheel stops, turret keeps tracking)
 * </pre>
 *
 * <p>Before INIT: turret pointing STRAIGHT FORWARD, robot still.
 */
@TeleOp(name = "APEX TeleOp 2.0 (match)", group = "Comp")
public class ApexAimTeleOp2 extends OpMode {

    private static final double MANUAL_TURRET_POWER = 0.35;
    private static final double AIM_TRIM_STEP_DEG = 0.5;
    private static final double RPM_TRIM_STEP = 25;
    private static final double SLOW_STEP = 0.05;

    // ---- Hardware ----
    private List<LynxModule> hubs;
    private MecanumDrive drive;
    private Odometry odometry;
    private Turret turret;
    private Shooter shooter;
    private BallSorter ballSorter;
    private HiveTracker hiveTracker;
    private AimController aim;
    private Feeder feeder;
    private Flower flower;

    // ---- Driver ----
    private boolean fieldCentric = false;
    private double fieldForwardRad = 0;
    private boolean slowMode = false;
    private int intakeMode = 0;          // +1 in, -1 out, 0 off
    private boolean transferOn = false;

    /**
     * GP2 RB fires the transfer for this long and then stops it by itself.
     *
     * <p>Asked for on 2026-12-18: "that's all we are ever using and it's easier to click once
     * instead of twice". It used to be a TOGGLE -- one click on, a second click off -- which is the
     * two clicks. GP1 RB is still the toggle, for hand-loading, so both behaviours are available.
     * 0.3 s at first; the team asked for 0.2 s on 2026-12-18.
     */
    public static double TRANSFER_PULSE_MS = 200;

    /** When the GP2 pulse ends. 0 = no pulse running. */
    private long transferPulseUntilNano = 0;

    private boolean transferPulsing() {
        return transferPulseUntilNano != 0 && System.nanoTime() < transferPulseUntilNano;
    }

    // ---- Gunner ----
    private boolean aimOn = true;
    private boolean shooterOn = true;    // GP2 touchpad: flywheel off while the turret keeps tracking
    private boolean shotPending = false;
    private boolean tablePage = false;
    private double aimTrimDeg = 0;
    private boolean wasReady, wasVolley;
    private String note = "";
    private int ledState = -1;

    private final Gamepad prev1 = new Gamepad();
    private final Gamepad prev2 = new Gamepad();

    // ---- Loop timing ----
    private long lastLoopNano;
    private double loopMs, loopMaxMs, windowMaxMs;
    private long windowStartNano;

    /**
     * Turret power ceiling for THIS OpMode only, raised from the committed 0.35.
     *
     * <p>0.35 lets the turret turn at powerToRate(0.35) = 74.6 deg/s. A drivetrain spins far
     * faster than that, so once the chassis passes about 165 deg/s the aim error stops being able
     * to change the applied power at all and the turret simply falls behind, loses the tag, and
     * can end up driving its own soft limit. 0.55 raises the ceiling to about 158 deg/s.
     *
     * <p>Kept OUT of RobotConstants on purpose. 0.35 was chosen by a sweep whose hardest case was
     * a 90 deg/s chassis turn, and the turret has no position sensor, so a faster slew is only
     * safe until it is shown not to be. This OpMode is where that gets found out, while
     * "APEX TeleOp (auto-aim)" keeps the value that already scores.
     */
    /** From RobotConstants so T22 and the autos cannot drift away from it. Change it there. */
    private static final double TURRET_CAP = RobotConstants.Turret.MATCH_MAX_POWER;

    /**
     * RobotConstants.Turret.MAX_POWER is a process-wide static, so raising it here would follow
     * the robot into every OpMode run afterwards -- including the committed TeleOp this one is
     * supposed to leave alone. Saved at init, put back in stop().
     */
    private double savedTurretCap = RobotConstants.Turret.MAX_POWER;

    @Override
    public void init() {
        savedTurretCap = RobotConstants.Turret.MAX_POWER;   // re-read: T22/T23 may have tuned it
        RobotConstants.Turret.MAX_POWER = TURRET_CAP;

        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        drive = new MecanumDrive(hardwareMap);
        odometry = new Odometry(hardwareMap);          // robot must be still: IMU calibrates
        turret = new Turret(hardwareMap);
        shooter = new Shooter(hardwareMap);
        ballSorter = new BallSorter(hardwareMap);
        hiveTracker = new HiveTracker(hardwareMap);
        aim = new AimController(odometry, hiveTracker, turret, shooter, ballSorter);
        feeder = new Feeder(hardwareMap, shooter);
        feeder.setAimGate(aim::isAimedForShot);
        flower = new Flower(hardwareMap);              // does not move until START

        turret.zeroHere();                            // turret MUST be pointing straight forward
        aim.setAssumedBall(BallType.POLLEN);
        aim.setSearchCentreRad(0);
        aim.setPreSpinRpm(Math.min(RobotConstants.Shoot.DEFAULT_RPM,
                RobotConstants.Shoot.MAX_FLYWHEEL_RPM));

        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
        // 100 ms, not 50: telemetry shares the WiFi with the gamepads. Halving it frees air time
        // and the screen still updates 10 times a second.
        telemetry.setMsTransmissionInterval(100);
        telemetry.addLine("APEX TeleOp -- starting camera...");
        telemetry.update();
        hiveTracker.setManualExposure();
    }

    @Override
    public void init_loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        odometry.update();
        hiveTracker.update(odometry, turret.getAngleRad());

        if (gamepad1.b || gamepad2.b) RobotConstants.alliance = RobotConstants.Alliance.RED;
        if (gamepad1.x || gamepad2.x) RobotConstants.alliance = RobotConstants.Alliance.BLUE;

        telemetry.addLine("APEX TELEOP (auto-aim)");
        telemetry.addLine();
        telemetry.addLine(String.format(">>> ALLIANCE: %s <<<   (CIRCLE = RED, SQUARE = BLUE)",
                RobotConstants.alliance));
        telemetry.addLine("Turret pointing STRAIGHT FORWARD?  Robot still?");
        telemetry.addLine();
        telemetry.addData("Camera", "%s  %.0f fps", hiveTracker.getVisionPortal().getCameraState(),
                hiveTracker.getVisionPortal().getFps());
        telemetry.addData("HIVE", hiveTracker.hasTarget()
                ? String.format("SEEN  %s  %.0f in", hiveTracker.getLastClusterName(),
                        hiveTracker.getLastRange())
                : "not seen yet (fine -- the turret will look for it)");
        telemetry.addData("Odometry", odometry.getStatusText());
        telemetry.addLine();
        telemetry.addLine("GP1 = DRIVER (drive + intake)   GP2 = GUNNER (shoot)");
        telemetry.addLine("Press START.");
        telemetry.update();
    }

    @Override
    public void start() {
        // (Live view is NOT paused any more: with it paused the turret swept and never locked.)
        lastLoopNano = System.nanoTime();
        windowStartNano = lastLoopNano;
        flower.stow();                                 // for now the flower stays folded up all match
        fieldForwardRad = odometry.getHeadingRad();
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        timing();

        odometry.update();
        ballSorter.update();
        hiveTracker.update(odometry, turret.getAngleRad(), turret.getRateRadPerSec());

        driver();
        gunner();

        // All four balls of a burst leave on the SAME line -- see AimController.setAimLocked.
        aim.setAimLocked(feeder.isVolleyActive());
        aim.setAimingEnabled(aimOn);
        aim.setFlywheelEnabled(shooterOn);
        aim.update();
        fire();
        mechanisms();
        feeder.update();

        lights();
        screen();

        prev1.copy(gamepad1);
        prev2.copy(gamepad2);
    }

    private void timing() {
        long now = System.nanoTime();
        double ms = (now - lastLoopNano) / 1e6;
        lastLoopNano = now;
        loopMs = 0.9 * loopMs + 0.1 * ms;
        windowMaxMs = Math.max(windowMaxMs, ms);
        if (now - windowStartNano > 2_000_000_000L) {   // worst loop of the last 2 seconds
            loopMaxMs = windowMaxMs;
            windowMaxMs = 0;
            windowStartNano = now;
        }
    }

    /** A trigger used as a button: true once per squeeze. */
    private static boolean click(float trigger, boolean[] held) {
        if (!held[0] && trigger > 0.5) { held[0] = true; return true; }
        if (held[0] && trigger < 0.2) held[0] = false;
        return false;
    }

    private final boolean[] rt1 = new boolean[1], lt1 = new boolean[1], rt2 = new boolean[1];

    // =============================================================================================
    // GAMEPAD 1 -- DRIVER
    // =============================================================================================

    private void driver() {
        // ---- Slow mode: Y toggles, d-pad up/down changes its speed ----
        if (gamepad1.y && !prev1.y) {
            slowMode = !slowMode;
            gamepad1.rumble(slowMode ? 300 : 120);
        }
        if (gamepad1.dpad_up && !prev1.dpad_up) {
            RobotConstants.Drive.SLOW_MODE_SCALE =
                    Math.min(1.0, RobotConstants.Drive.SLOW_MODE_SCALE + SLOW_STEP);
        }
        if (gamepad1.dpad_down && !prev1.dpad_down) {
            RobotConstants.Drive.SLOW_MODE_SCALE =
                    Math.max(0.2, RobotConstants.Drive.SLOW_MODE_SCALE - SLOW_STEP);
        }

        if (gamepad1.x && !prev1.x) { fieldCentric = !fieldCentric; gamepad1.rumble(150); }
        if (gamepad1.back && !prev1.back) { fieldForwardRad = odometry.getHeadingRad(); gamepad1.rumble(150); }

        double forward = MecanumDrive.shapeStick(-gamepad1.left_stick_y);
        double left    = MecanumDrive.shapeStick(-gamepad1.left_stick_x);
        double turn    = MecanumDrive.shapeStick(-gamepad1.right_stick_x);
        double scale   = slowMode ? RobotConstants.Drive.SLOW_MODE_SCALE : 1.0;
        if (fieldCentric) {
            drive.driveFieldCentric(forward * scale, left * scale, turn * scale,
                    Ballistics.wrapRad(odometry.getHeadingRad() - fieldForwardRad));
        } else {
            drive.driveRobotCentric(forward * scale, left * scale, turn * scale);
        }

        // ---- Intake: RT click = IN on/off, LT click = OUT on/off ----
        if (click(gamepad1.right_trigger, rt1)) intakeMode = intakeMode == 1 ? 0 : 1;
        if (click(gamepad1.left_trigger, lt1))  intakeMode = intakeMode == -1 ? 0 : -1;

        // ---- Transfer: RB click on/off ----
        if (gamepad1.right_bumper && !prev1.right_bumper) transferOn = !transferOn;

        // ---- B: intake + transfer off ----
        if (gamepad1.b && !prev1.b) { intakeMode = 0; transferOn = false; }
    }

    // =============================================================================================
    // GAMEPAD 2 -- GUNNER
    // =============================================================================================

    private void gunner() {
        if (gamepad2.touchpad && !prev2.touchpad) {
            shooterOn = !shooterOn;
            if (!shooterOn) { shotPending = false; feeder.cancelQueued(); }
            gamepad2.rumble(shooterOn ? 120 : 400);
            note = shooterOn ? "Shooter ON" : "Shooter OFF (turret still tracks). Touchpad = on";
        }
        if (gamepad2.a && !prev2.a) {
            aimOn = !aimOn;
            if (aimOn) shooterOn = true;
            if (!aimOn) { shotPending = false; feeder.cancelQueued(); }
            note = aimOn ? "Auto-aim ON" : "Auto-aim OFF (turret released, flywheel coasting)";
        }
        if (gamepad2.b && !prev2.b) {
            aimOn = false;
            shotPending = false;
            feeder.cancelQueued();
            intakeMode = 0;
            transferOn = false;
            note = "STOPPED everything. A turns auto-aim back on.";
        }
        if (gamepad2.x && !prev2.x) {
            hiveTracker.resetEstimate();
            note = "Target forgotten -- looking again";
        }
        if (gamepad2.y && !prev2.y) {
            aim.setLeadEnabled(!aim.isLeadEnabled());
            note = aim.isLeadEnabled() ? "Lead ON (match setting)" : "Lead OFF (aims straight at it)";
        }
        if (gamepad2.back && !prev2.back) {
            tablePage = !tablePage;
            note = tablePage ? "RPM TABLE page" : "Normal page";
        }
        if (gamepad2.left_stick_button && !prev2.left_stick_button) {
            RobotConstants.Feed.WAIT_FOR_RECOVERY = !RobotConstants.Feed.WAIT_FOR_RECOVERY;
            note = RobotConstants.Feed.WAIT_FOR_RECOVERY
                    ? "ACCURATE burst: each ball waits for full speed"
                    : "FAST burst: all balls non-stop";
        }
        // GP2 RB: a 0.2 s PULSE, not a toggle. Pressing it again restarts the pulse, which is
        // what you want when a ball does not quite clear. GP1 RB is still the on/off toggle.
        if (gamepad2.right_bumper && !prev2.right_bumper) {
            transferPulseUntilNano = System.nanoTime() + (long) (TRANSFER_PULSE_MS * 1e6);
        }

        // ---- D-pad ----
        if (gamepad2.dpad_up && !prev2.dpad_up)
            ShotTable.setTrimRpm(ShotTable.getTrimRpm() + RPM_TRIM_STEP);
        if (gamepad2.dpad_down && !prev2.dpad_down)
            ShotTable.setTrimRpm(ShotTable.getTrimRpm() - RPM_TRIM_STEP);
        boolean leftP = gamepad2.dpad_left && !prev2.dpad_left;
        boolean rightP = gamepad2.dpad_right && !prev2.dpad_right;
        if (!tablePage) {
            if (leftP)  aimTrimDeg += AIM_TRIM_STEP_DEG;
            if (rightP) aimTrimDeg -= AIM_TRIM_STEP_DEG;
            aim.setAimTrimRad(Math.toRadians(aimTrimDeg));
        } else {
            Ballistics.Solution s = aim.getSolution();
            if (rightP) saveTablePoint(s);
            if (leftP) {
                note = ShotTable.removeNearest(s.tableDistanceIn)
                        ? "Deleted the point nearest " + Math.round(s.tableDistanceIn) + " in"
                        : "Table is already empty";
            }
        }

        double stick = gamepad2.right_stick_x;
        // DEAD BAND 0.35, not 0.15. Any non-zero manual power makes AimController.driveTurret()
        // call turret.setRawPower() and skip turret.update() ENTIRELY -- auto-aim is not merely
        // overridden, it stops running. A gunner's right stick resting at 0.16, or a worn stick
        // that does not centre, therefore kills aiming silently for the whole match. T22 never
        // calls this at all, which is exactly why T22 aims and this OpMode did not.
        aim.setManualTurretPower(Math.abs(stick) > 0.35 ? -stick * MANUAL_TURRET_POWER : 0);
    }

    private void saveTablePoint(Ballistics.Solution s) {
        if (!hiveTracker.hasTarget() || s.tableDistanceIn <= 0) {
            note = "Can't save: the HIVE is not seen";
        } else if (odometry.getSpeed() > 3) {
            note = "Can't save while moving -- stand still";
        } else if (s.flywheelRpm > RobotConstants.Shoot.MAX_FLYWHEEL_RPM) {
            note = "Can't save: over the max RPM -- move closer";
        } else {
            ShotTable.add(s.tableDistanceIn, s.flywheelRpm);
            ShotTable.setTrimRpm(0);
            gamepad2.rumble(300);
            note = String.format("SAVED %.0f in = %.0f rpm (%d points)",
                    s.tableDistanceIn, s.flywheelRpm, ShotTable.size());
        }
    }

    /** RT tap = shoot all when READY. LT held while tapping RT = shoot NOW. */
    private void fire() {
        if (click(gamepad2.right_trigger, rt2)) {
            if (!aimOn) {
                note = "Auto-aim is OFF. Press CROSS (X) first.";
            } else if (!shooterOn) {
                note = "Shooter is OFF. Press the TOUCHPAD first.";
            } else if (shotPending || feeder.isVolleyActive()) {
                shotPending = false;
                feeder.cancelQueued();
                note = "Shot cancelled.";
            } else if (gamepad2.left_trigger > 0.5) {
                feeder.startVolley(RobotConstants.Feed.VOLLEY_BALLS, false);
                note = "FORCED shot (aim check skipped)";
            } else {
                shotPending = true;
                note = "";
            }
        }
        if (shotPending && aim.isReadyToFire()) {
            shotPending = false;
            feeder.startVolley(RobotConstants.Feed.VOLLEY_BALLS);
        }

        boolean ready = aim.isReadyToFire();
        if (ready && !wasReady) gamepad2.rumble(200);
        wasReady = ready;

        boolean volley = feeder.isVolleyActive();
        if (!volley && wasVolley) gamepad1.rumbleBlips(2);   // driver: "empty, go collect"
        wasVolley = volley;
    }

    /**
     * Intake + transfer from the toggles. A volley owns both while it shoots (the Feeder ignores
     * these calls then). While a shot is waiting for READY the transfer holds still, so no ball
     * is pushed into the wheel early.
     */
    private void mechanisms() {
        double intakePower = intakeMode * Intake.MAIN_POWER;

        // INDEPENDENT, as asked for on 2026-12-15: the transfer button means the same thing
        // whether or not the intake is running. It used to drop to TRANSFER_WITH_INTAKE_POWER
        // (40%) the moment the intake came on, so the same press did two different things
        // depending on a toggle on the other trigger, with nothing on screen to say so.
        double transferMag = RobotConstants.Feed.TRANSFER_CLICK_POWER;
        double transferPower = 0;
        if (gamepad1.left_bumper || gamepad2.left_bumper) transferPower = -transferMag;
        else if (transferOn || transferPulsing()) transferPower = transferMag;
        if (shotPending || feeder.isVolleyActive()) transferPower = 0;

        feeder.manualIntake(intakePower);
        feeder.manualTransfer(transferPower);
    }

    // =============================================================================================
    // Lights + screen
    // =============================================================================================

    private void lights() {
        int state;
        if (!aimOn) state = 0;
        else if (feeder.isRapidFiring()) state = 1;
        else if (aim.isReadyToFire()) state = 2;
        else if (hiveTracker.hasTarget()) state = 3;
        else state = 4;
        if (state == ledState) return;
        ledState = state;
        double r, g, b;
        switch (state) {
            case 1:  r = 1; g = 0; b = 1; break;   // purple: shooting
            case 2:  r = 0; g = 1; b = 0; break;   // green: READY
            case 3:  r = 1; g = 0.6; b = 0; break; // orange: tracking
            case 4:  r = 1; g = 0; b = 0; break;   // red: no target
            default: r = 0; g = 0; b = 1; break;   // blue: aim off
        }
        gamepad2.setLedColor(r, g, b, Gamepad.LED_DURATION_CONTINUOUS);
    }

    private void screen() {
        Ballistics.Solution s = aim.getSolution();

        String status;
        if (!aimOn)                      status = "AUTO-AIM OFF  -> GP2 CROSS (X)";
        else if (feeder.isRapidFiring()) status = feeder.getWaitReason().isEmpty()
                ? String.format(">>>  SHOOTING  ball %d  <<<", feeder.getVolleyBalls() + 1)
                : String.format(">>>  SHOOTING  ball %d waits for %s", feeder.getVolleyBalls() + 1,
                        feeder.getWaitReason());
        // MANUAL FIRST. While the stick is driving the turret, auto-aim is not running at all, so
        // READY would be a lie -- it can read true by accident and hide the one line that explains
        // why nothing is going in. This must outrank every other status.
        else if (aim.isTurretManual())   status = "TURRET BY HAND -- LET GO OF THE RIGHT STICK";
        else if (aim.isFlipping())       status = "TURRET FLIPPING round to the other side...";
        else if (aim.isReadyToFire())    status = shotPending ? "FIRING..." : "#####  READY -> R2  #####";
        else if (shotPending)            status = "R2 pressed, waiting: " + aim.getReadinessText();
        else                             status = aim.getReadinessText();
        telemetry.addLine(status);

        if (hiveTracker.hasTarget()) {
            telemetry.addData("HIVE    ", "%s %.0f in  %s", hiveTracker.getLastClusterName(),
                    hiveTracker.getLastRange(), hiveTracker.isSightingLive() ? "LIVE" : "remembered");
        } else {
            telemetry.addData("HIVE    ", aim.isFlipping() ? "flipping to the far side"
                    : aim.isSearchingFull() ? "searching: full sweep, limit to limit"
                    : aim.isSearching() ? "searching near the last spot" : "NOT SEEN");
        }
        telemetry.addData("TAGS    ", "%s  [you are %s]", tagsLine(), RobotConstants.alliance);
        if (s.valid) {
            telemetry.addData("SHOT    ", "%3.0f in -> %4.0f rpm | wheel %4.0f",
                    s.tableDistanceIn, s.flywheelRpm, shooter.getCurrentRpm());
        } else {
            telemetry.addData("SHOT    ", "%s | wheel %4.0f",
                    aimOn ? s.failReason : "-", shooter.getCurrentRpm());
        }
        double lead = s.valid ? Math.toDegrees(s.leadAngleRad) : 0;
        telemetry.addData("MOVING  ", "%4.1f in/s lead %+4.1f deg [TRIANGLE %s]",
                odometry.getSpeed(), lead, aim.isLeadEnabled() ? "ON" : "OFF");
        telemetry.addData("TRIMS   ", "aim %+.1f | rpm %+.0f | %s burst (L3 click)",
                aimTrimDeg, ShotTable.getTrimRpm(),
                RobotConstants.Feed.WAIT_FOR_RECOVERY ? "ACCURATE" : "FAST");
        if (tablePage) {
            telemetry.addLine("--- RPM TABLE (SHARE = close) ---");
            telemetry.addData("Here ", "%.0f in -> %.0f rpm (trim %+.0f)",
                    s.tableDistanceIn, s.flywheelRpm, ShotTable.getTrimRpm());
            telemetry.addData("TABLE", ShotTable.describe());
            telemetry.addLine("Stand still, R2, UP if short / DOWN if long,");
            telemetry.addLine("goes in -> RIGHT = SAVE.  LEFT = delete nearest.");
        }
        telemetry.addData("TURRET  ", "%+6.1f deg  %s", turret.getAngleDeg(),
                turret.isVisionFresh() ? "camera" : "estimate");
        telemetry.addData("LAST    ", feeder.getLastBurstEnd());
        telemetry.addLine();

        String transferText = !transferOn && !transferPulsing()
                && !gamepad1.left_bumper && !gamepad2.left_bumper ? "off"
                : String.format("%s %.0f%%", (gamepad1.left_bumper || gamepad2.left_bumper) ? "BACK"
                                : transferPulsing() ? "PULSE" : "ON",
                        100 * (intakeMode != 0 ? RobotConstants.Feed.TRANSFER_WITH_INTAKE_POWER
                                               : RobotConstants.Feed.TRANSFER_CLICK_POWER));
        telemetry.addData("INTAKE  ", "%s | transfer %s",
                feeder.isRapidFiring() ? "SHOOTING" : intakeMode > 0 ? "IN" : intakeMode < 0 ? "OUT" : "off",
                transferText);
        telemetry.addData("SHOOTER ", !aimOn ? "off (auto-aim off, CROSS)"
                : shooterOn ? "ON  (touchpad = off)" : "OFF (touchpad = on), turret still tracking");
        telemetry.addData("FLOWER  ", flower.status());
        telemetry.addData("DRIVE   ", "%s | %s",
                fieldCentric ? "FIELD-centric" : "robot-centric",
                slowMode ? String.format("SLOW %.0f%%", 100 * RobotConstants.Drive.SLOW_MODE_SCALE)
                         : String.format("full (slow = %.0f%%)", 100 * RobotConstants.Drive.SLOW_MODE_SCALE));
        String fault = shooter.getFaultText();
        if (fault != null) telemetry.addLine("!! " + fault);
        if (!note.isEmpty()) telemetry.addLine(">> " + note);
        telemetry.addData("SYSTEM  ", "loop %2.0f ms (worst %2.0f) | cam %2.0f fps | %.1f V",
                loopMs, loopMaxMs, hiveTracker.getVisionPortal().getFps(), shooter.getBatteryVolts());
        telemetry.update();
    }

    /** Every tag group the camera sees and why it is or is not used (same as T18). */
    private String tagsLine() {
        StringBuilder sb = new StringBuilder();
        int singles = 0;
        for (AprilTagDetection d : hiveTracker.getRawDetections()) {
            if (!(d instanceof AprilTagClusterDetection)) { singles++; continue; }
            AprilTagClusterDetection c = (AprilTagClusterDetection) d;
            if (c.metadata == null) continue;
            String why;
            BiobuzzTags.Cluster known = BiobuzzTags.byShortName(c.metadata.shortName);
            if (c.ftcPose == null) why = "no pose";
            else if (c.percentClusterFound < RobotConstants.Hive.MIN_PERCENT_CLUSTER_FOUND) why = "too few tags";
            else if (known != null && known.alliance != RobotConstants.alliance) why = "WRONG ALLIANCE";
            else if (c.metadata.shortName.equals(hiveTracker.getLockedClusterName())) why = "AIMING";
            else if (hiveTracker.getLockedClusterName() != null) why = "ignored";
            else why = "USED";
            if (sb.length() > 0) sb.append(", ");
            sb.append(String.format("%s %d%% %s", c.metadata.shortName, c.percentClusterFound, why));
        }
        if (singles > 0) sb.append(sb.length() > 0 ? ", " : "").append(singles).append(" other");
        return sb.length() == 0 ? "none in view" : sb.toString();
    }

    @Override
    public void stop() {
        // finally, so a throw anywhere in the shutdown cannot leave the raised ceiling behind for
        // the next OpMode -- which would silently be the committed TeleOp running at 0.55.
        try {
            stopEverything();
        } finally {
            RobotConstants.Turret.MAX_POWER = savedTurretCap;
        }
    }

    private void stopEverything() {
        drive.stop();
        feeder.cancelQueued();
        feeder.manualTransfer(0);
        feeder.manualIntake(0);
        aim.setAimingEnabled(false);
        turret.stop();
        shooter.stop();
        hiveTracker.close();
    }
}
