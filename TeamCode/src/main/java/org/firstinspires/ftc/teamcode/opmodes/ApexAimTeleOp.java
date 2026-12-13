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
 * APEX MATCH TELEOP -- 2 players, auto-aim turret, shoot on the move.
 *
 * <h2>Button names</h2>
 * Everything below, and everything on the screen, uses the names PRINTED ON A PS4 PAD, and the
 * code reads the matching alias field. That is deliberate: this file used to tell the gunner to
 * press "CROSS (X)" for auto-aim, while the SDK field {@code gamepad2.x} is the SQUARE button and was bound to
 * "forget target". Three names for one button and two meanings for "X" is how a driver presses
 * the wrong thing in a match.
 *
 * <h2>Gamepad 1 = DRIVER (drives everywhere, runs the intake)</h2>
 * <pre>
 *   Left stick      drive / strafe          Right stick   turn
 *   R2  (click)     intake IN   on/off      L2 (click)    intake OUT (reverse) on/off
 *   R1  (HOLD)      transfer up             L1 (HOLD)     transfer back (un-jam)
 *   TRIANGLE        SLOW MODE   on/off      D-pad up/dn   slow-mode speed +/- 5%
 *   CIRCLE          stop intake + belt + cancel a shot
 *   SQUARE          robot- / field-centric
 *   SHARE           field-centric: "the way I am facing now is forward"
 *   D-pad LEFT      flower DOWN (intake)   D-pad RIGHT   flower UP (stow)
 *   CROSS           flower HOLD (the in-between spot)
 * </pre>
 * Release the turn stick and the HEADING HOLD keeps the robot pointed where you left it. Touch
 * the stick and it hands the axis straight back. The screen's HOLD line says which.
 *
 * <p>While the intake runs the belt runs at {@code Feed.TRANSFER_WITH_INTAKE_POWER} (40%); with
 * the intake off it runs at {@code Feed.TRANSFER_CLICK_POWER}. Note that per Feeder's own
 * measurements the belt alone does not move balls -- it needs the intake running with it.
 *
 * <h2>Gamepad 2 = GUNNER (everything about shooting)</h2>
 * <pre>
 *   R2  (tap)       SHOOT ALL (waits for READY, gives up after 2.5 s)
 *   L2 + R2         shoot NOW, skip the aim check
 *   CROSS           auto-aim + flywheel on/off      CIRCLE   STOP everything
 *   SQUARE          forget target, look again       TRIANGLE moving-shot lead on/off
 *   D-pad up/down   farther / shorter (RPM +/-25)   D-pad left/right  aim trim
 *   Right stick     turn turret by hand (auto-aim must be ON)
 *   R1  (HOLD)      transfer up                    L1 (HOLD) transfer back
 *   L3 (stick click) ACCURATE / FAST burst
 *   TOUCHPAD        SHOOTER on/off -- the flywheel stops, the turret keeps tracking
 *   SHARE           RPM TABLE page (teach RPM per distance)
 * </pre>
 *
 * <p>Before INIT: turret pointing STRAIGHT FORWARD, robot still.
 */
@TeleOp(name = "APEX TeleOp (auto-aim)", group = "Comp")
public class ApexAimTeleOp extends OpMode {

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
    private double lastTransferPower;    // what was ACTUALLY commanded, for honest telemetry

    // ---- Gunner ----
    private boolean aimOn = true;
    private boolean shooterOn = true;    // GP2 touchpad: flywheel off while the turret keeps tracking
    private boolean shotPending = false;
    private long shotPendingNano;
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

    @Override
    public void init() {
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

        if (gamepad1.circle || gamepad2.circle) RobotConstants.alliance = RobotConstants.Alliance.RED;
        if (gamepad1.square || gamepad2.square) RobotConstants.alliance = RobotConstants.Alliance.BLUE;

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
        telemetry.addData("Vel frame", odometry.getVelocityFrameText());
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
        flower.stow();   // starts folded, so it cannot swing out during the auto-to-teleop transition
        fieldForwardRad = odometry.getHeadingRad();
        drive.resetHeadingHold();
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
        if (gamepad1.triangle && !prev1.triangle) {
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

        if (gamepad1.square && !prev1.square) { fieldCentric = !fieldCentric; gamepad1.rumble(150); }
        if (gamepad1.share && !prev1.share) { fieldForwardRad = odometry.getHeadingRad(); gamepad1.rumble(150); }

        double forward = MecanumDrive.shapeStick(-gamepad1.left_stick_y);
        double left    = MecanumDrive.shapeStick(-gamepad1.left_stick_x);
        double turn    = MecanumDrive.shapeStick(-gamepad1.right_stick_x);
        double scale   = slowMode ? RobotConstants.Drive.SLOW_MODE_SCALE : 1.0;

        // YAW NO LONGER COMES STRAIGHT FROM THE STICK. With the turn stick released the heading
        // hold owns the axis and keeps the robot pointed where the driver left it; the moment he
        // touches the stick it hands the axis straight back. This is the fix for "it doesn't move
        // straight when we move it straight" -- the yaw axis was entirely open loop.
        double yaw = drive.headingHoldYaw(turn, scale,
                odometry.getHeadingRad(), odometry.getHeadingVelRad(),
                forward != 0 || left != 0, odometry.isHealthy());

        if (fieldCentric) {
            drive.driveFieldCentric(forward * scale, left * scale, yaw,
                    Ballistics.wrapRad(odometry.getHeadingRad() - fieldForwardRad));
        } else {
            drive.driveRobotCentric(forward * scale, left * scale, yaw);
        }

        // ---- Intake: RT click = IN on/off, LT click = OUT on/off ----
        if (click(gamepad1.right_trigger, rt1)) intakeMode = intakeMode == 1 ? 0 : 1;
        if (click(gamepad1.left_trigger, lt1))  intakeMode = intakeMode == -1 ? 0 : -1;

        // ---- FLOWER INTAKE: a torque servo in POSITION mode on Control Hub servo port 0 ----
        //
        // Three spots, tuned with T24 and stored in RobotConstants.Flower. Grouped on the d-pad
        // so the driver can find them without looking: LEFT puts it down to pick up, RIGHT folds
        // it away, CROSS is the in-between hold. It starts STOWED at INIT so it cannot swing out
        // during the AUTO-to-TELEOP transition and foul something.
        if (gamepad1.dpad_left && !prev1.dpad_left) {
            flower.intake();
            note = "Flower DOWN";
        }
        if (gamepad1.dpad_right && !prev1.dpad_right) {
            flower.stow();
            note = "Flower UP";
        }
        if (gamepad1.cross && !prev1.cross) {
            flower.hold();
            note = "Flower HOLD";
        }

        // ---- CIRCLE: stop the mechanisms AND cancel anything the gunner has armed ----
        //
        // The cancel matters: shotPending and an active volley both force the driver's belt power
        // to 0 while the intake keeps running, and before this there was no way out from gamepad 1
        // at all. A gunner who taps R2 with no target in view could lock the driver out of the
        // belt and the un-jam button for the rest of the match.
        if (gamepad1.circle && !prev1.circle) {
            intakeMode = 0;
            shotPending = false;
            feeder.cancelQueued();
            note = "Driver stopped the mechanisms and cancelled the shot.";
        }
    }

    // =============================================================================================
    // GAMEPAD 2 -- GUNNER
    // =============================================================================================

    private void gunner() {
        // TOUCHPAD: park the flywheel without losing the lock. Useful between cycles -- the
        // wheel is the loud, battery-hungry part, and the turret keeps the HIVE tracked so the
        // next shot does not start by hunting for it.
        if (gamepad2.touchpad && !prev2.touchpad) {
            shooterOn = !shooterOn;
            if (!shooterOn) { shotPending = false; feeder.cancelQueued(); }
            gamepad2.rumble(shooterOn ? 120 : 400);
            note = shooterOn ? "Shooter ON" : "Shooter OFF (turret still tracks). Touchpad = on";
        }
        if (gamepad2.cross && !prev2.cross) {
            aimOn = !aimOn;
            if (aimOn) shooterOn = true;
            if (!aimOn) { shotPending = false; feeder.cancelQueued(); }
            note = aimOn ? "Auto-aim ON" : "Auto-aim OFF (turret released, flywheel coasting)";
        }
        if (gamepad2.circle && !prev2.circle) {
            aimOn = false;
            shotPending = false;
            feeder.cancelQueued();
            intakeMode = 0;
            // This reaches across and stops the DRIVER's intake, so tell the driver rather than
            // leaving them to discover that their own toggle now reads inverted.
            gamepad1.rumbleBlips(3);
            gamepad1.setLedColor(1, 0, 0, 600);
            note = "STOPPED everything. GP2 CROSS turns auto-aim back on.";
        }
        if (gamepad2.square && !prev2.square) {
            hiveTracker.resetEstimate();
            note = "Target forgotten -- looking again";
        }
        if (gamepad2.triangle && !prev2.triangle) {
            aim.setLeadEnabled(!aim.isLeadEnabled());
            note = aim.isLeadEnabled() ? "Lead ON (match setting)" : "Lead OFF (aims straight at it)";
        }
        if (gamepad2.share && !prev2.share) {
            tablePage = !tablePage;
            note = tablePage ? "RPM TABLE page" : "Normal page";
        }
        if (gamepad2.left_stick_button && !prev2.left_stick_button) {
            RobotConstants.Feed.WAIT_FOR_RECOVERY = !RobotConstants.Feed.WAIT_FOR_RECOVERY;
            note = RobotConstants.Feed.WAIT_FOR_RECOVERY
                    ? "ACCURATE burst: each ball waits for full speed"
                    : "FAST burst: all balls non-stop";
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

        // AimController only reaches driveTurret() while aiming is enabled, so with auto-aim OFF
        // this stick does nothing at all. Say so rather than letting the gunner push a dead stick.
        double stick = gamepad2.right_stick_x;
        aim.setManualTurretPower(Math.abs(stick) > 0.15 ? -stick * MANUAL_TURRET_POWER : 0);
        if (!aimOn && Math.abs(stick) > 0.15) {
            note = "Turret stick needs auto-aim ON (GP2 CROSS).";
        }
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
                note = "Auto-aim is OFF. Press CROSS first.";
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
                shotPendingNano = System.nanoTime();
                note = "";
            }
        }
        if (shotPending && aim.isReadyToFire()) {
            shotPending = false;
            feeder.startVolley(RobotConstants.Feed.VOLLEY_BALLS);
        }
        // GIVE UP rather than stay armed forever. While armed the belt is forced to 0, so an arm
        // that can never be satisfied -- no target in view, flywheel never settling -- is a quiet
        // lockout of the driver's loading controls. Three blips so the gunner knows why.
        if (shotPending && System.nanoTime() - shotPendingNano > 2_500_000_000L) {
            shotPending = false;
            gamepad2.rumbleBlips(3);
            note = "Shot timed out: " + aim.getReadinessText();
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

        // R1 IS A HOLD, NOT A TOGGLE, on both pads.
        //
        // It used to be one shared `transferOn` latch that either pad could flip. Two problems,
        // both real in a match: simultaneous presses cancelled to no change, and neither driver
        // could tell who owned the belt or that it was still running. A momentary hold cannot
        // desynchronise -- the belt runs while either driver holds it and stops when both let go
        // -- and it cannot be left on by accident. Reverse wins over forward, which is the right
        // priority for an un-jam.
        boolean reverse = gamepad1.left_bumper || gamepad2.left_bumper;
        boolean forward = (gamepad1.right_bumper || gamepad2.right_bumper) && !reverse;

        double transferMag = intakeMode != 0
                ? RobotConstants.Feed.TRANSFER_WITH_INTAKE_POWER
                : RobotConstants.Feed.TRANSFER_CLICK_POWER;
        double transferPower = reverse ? -transferMag : forward ? transferMag : 0;
        if (shotPending || feeder.isVolleyActive()) transferPower = 0;

        lastTransferPower = transferPower;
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
        if (!aimOn)                      status = "AUTO-AIM OFF  -> GP2 CROSS";
        else if (feeder.isRapidFiring()) status = feeder.getWaitReason().isEmpty()
                ? String.format(">>>  SHOOTING  ball %d  <<<", feeder.getVolleyBalls() + 1)
                : String.format(">>>  SHOOTING  ball %d waits for %s", feeder.getVolleyBalls() + 1,
                        feeder.getWaitReason());
        else if (aim.isFlipping())       status = "TURRET FLIPPING round to the other side...";
        else if (aim.isReadyToFire())    status = shotPending ? "FIRING..." : "#####  READY -> R2  #####";
        else if (shotPending)            status = "R2 pressed, waiting: " + aim.getReadinessText();
        else if (aim.isTurretManual())   status = "TURRET BY HAND (let go of the stick)";
        else                             status = aim.getReadinessText();
        telemetry.addLine(status);

        if (hiveTracker.hasAimPoint()) {
            telemetry.addData("HIVE    ", hiveTracker.getStateText());
            if (hiveTracker.getState() != HiveTracker.TargetState.LIVE) {
                telemetry.addData("  since ", "%.0f in driven, %+.0f deg turned",
                        hiveTracker.getPathSinceLatchIn(), hiveTracker.getNetTurnSinceLatchDeg());
            }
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

        // The REAL commanded number, not the button state. The old line said "ON 100%" whenever
        // the button was latched, including the whole time a shot was armed and the belt was being
        // forced to zero -- so the screen disagreed with the robot at exactly the confusing moment.
        String owner = (gamepad1.left_bumper || gamepad1.right_bumper) ? " [GP1]"
                     : (gamepad2.left_bumper || gamepad2.right_bumper) ? " [GP2]" : "";
        String transferText = lastTransferPower == 0
                ? ((shotPending || feeder.isVolleyActive()) ? "held for the shot" : "off")
                : String.format("%s %.0f%%%s", lastTransferPower < 0 ? "BACK" : "UP",
                        100 * Math.abs(lastTransferPower), owner);
        telemetry.addData("INTAKE  ", "%s | transfer %s",
                feeder.isRapidFiring() ? "SHOOTING" : intakeMode > 0 ? "IN" : intakeMode < 0 ? "OUT" : "off",
                transferText);
        telemetry.addData("HOLD    ", drive.getHoldText(odometry.getHeadingRad()));
        telemetry.addData("SHOOTER ", !aimOn ? "off (auto-aim off, CROSS)"
                : shooterOn ? "ON  (touchpad = off)" : "OFF (touchpad = on), turret still tracking");
        telemetry.addData("FLOWER  ", flower.status());
        telemetry.addData("DRIVE   ", "%s | %s",
                fieldCentric ? "FIELD-centric" : "robot-centric",
                slowMode ? String.format("SLOW %.0f%%", 100 * RobotConstants.Drive.SLOW_MODE_SCALE)
                         : String.format("full (slow = %.0f%%)", 100 * RobotConstants.Drive.SLOW_MODE_SCALE));
        String fault = shooter.getFaultText();
        if (fault != null) telemetry.addLine("!! " + fault);
        if (odometry.isVelocityFrameWrong()) {
            // Worth shouting about: with this wrong the turret leads correctly along one axis and
            // BACKWARDS along the other, which from the driver's seat is almost undebuggable.
            telemetry.addLine("!! " + odometry.getVelocityFrameText());
        }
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
