package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.AimController;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.BallSorter;
import org.firstinspires.ftc.teamcode.subsystems.Feeder;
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
 * T18 -- the whole shooting system at once, driven the way a match is driven.
 *
 * <p>Camera finds the HIVE, the turret tracks it ALL THE TIME, odometry supplies the robot's speed
 * so the turret leads the shot while driving, the flywheel speed comes from the distance, and one
 * tap of RT fires all 4 the moment every check passes. Nothing here is saved: when you like the
 * feel, copy the numbers on the screen into RobotConstants.
 *
 * <h2>Two people</h2>
 * <b>Gamepad 1 = DRIVER</b>: drives everywhere and runs the intake.
 * <b>Gamepad 2 = GUNNER</b>: everything about shooting.
 *
 * <h2>Before INIT</h2>
 * Turret pointing STRAIGHT FORWARD (it has no sensor: INIT declares "this is forward"), robot
 * still (the IMU calibrates).
 */
@TeleOp(name = "T18 Aim + Shoot (full robot)", group = "Test")
public class T18_AimShootTest extends OpMode {

    private static final double MANUAL_TURRET_POWER = 0.35;
    private static final double AIM_TRIM_STEP_DEG = 0.5;
    private static final double RPM_TRIM_STEP = 25;
    private static final int PAGE_NORMAL = 0, PAGE_TABLE = 1, PAGE_TURRET = 2;
    private static final double AIM_BAR_RANGE_DEG = 10;   // the bar spans +/- this
    private static final int AIM_BAR_HALF = 10;           // characters each side of centre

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

    // ---- Driver state ----
    private boolean fieldCentric = false;
    private double fieldForwardRad = 0;   // heading that counts as "away from the driver"

    // ---- Gunner state ----
    private boolean aimOn = true;
    private boolean shotPending = false;  // RT tapped, waiting for READY
    private int page = PAGE_NORMAL;
    private double aimTrimDeg = 0;
    private boolean rtHeld = false;
    private boolean wasReady = false, wasVolley = false;
    private String note = "";
    private int ledState = -1;

    // ---- Turret-direction check ----
    private double prevBearing, prevPower;
    private int wrongWay;

    // ---- Edge detection ----
    private final Gamepad prev1 = new Gamepad();
    private final Gamepad prev2 = new Gamepad();

    // ---- Timing ----
    private long lastLoopNano;
    private double loopMs;

    @Override
    public void init() {
        // Bulk reads: every motor/encoder read on a hub costs one transaction per loop instead of
        // one each. This is the single biggest thing for a smooth, fast loop.
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        drive = new MecanumDrive(hardwareMap);
        odometry = new Odometry(hardwareMap);          // zeroes pose + calibrates IMU: robot still
        turret = new Turret(hardwareMap);
        shooter = new Shooter(hardwareMap);
        ballSorter = new BallSorter(hardwareMap);
        hiveTracker = new HiveTracker(hardwareMap);
        aim = new AimController(odometry, hiveTracker, turret, shooter, ballSorter);
        feeder = new Feeder(hardwareMap, shooter);
        feeder.setAimGate(aim::isAimedForShot);       // each ball waits for the turret too

        turret.zeroHere();                             // turret MUST be pointing straight forward
        aim.setAssumedBall(BallType.POLLEN);           // no colour sensor: we fire POLLEN
        aim.setSearchCentreRad(0);
        aim.setPreSpinRpm(Math.min(RobotConstants.Shoot.DEFAULT_RPM,
                RobotConstants.Shoot.MAX_FLYWHEEL_RPM));

        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
        telemetry.setMsTransmissionInterval(50);
        telemetry.addLine("T18 AIM + SHOOT -- starting camera...");
        telemetry.update();
        hiveTracker.setManualExposure();               // short exposure: sharp tags while moving
    }

    @Override
    public void init_loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        odometry.update();
        hiveTracker.update(odometry, turret.getAngleRad());

        // ---- Alliance: the turret only aims at OUR alliance's tags ----
        if (gamepad1.b || gamepad2.b) RobotConstants.alliance = RobotConstants.Alliance.RED;
        if (gamepad1.x || gamepad2.x) RobotConstants.alliance = RobotConstants.Alliance.BLUE;

        telemetry.addLine("T18 AIM + SHOOT TEST");
        telemetry.addLine();
        telemetry.addLine(String.format(">>> ALLIANCE: %s <<<   (B = RED, X = BLUE)",
                RobotConstants.alliance));
        telemetry.addData("TAGS", tagsLine());
        telemetry.addLine();
        telemetry.addLine("Turret pointing STRAIGHT FORWARD?  Robot still?");
        telemetry.addLine("Balls WILL fly. Safety glasses on.");
        telemetry.addLine();
        telemetry.addData("Camera", "%s  %.0f fps", hiveTracker.getVisionPortal().getCameraState(),
                hiveTracker.getVisionPortal().getFps());
        telemetry.addData("HIVE", hiveTracker.hasTarget()
                ? String.format("SEEN  %s  %.0f in", hiveTracker.getLastClusterName(),
                        hiveTracker.getLastRange())
                : "not seen yet (fine -- the turret will look for it)");
        telemetry.addData("Odometry", odometry.getStatusText());
        if (!feeder.hasIntake()) telemetry.addLine("!! No 'intakemain' in the config");
        telemetry.addLine();
        telemetry.addLine("GP1 = DRIVER (drive + intake)   GP2 = GUNNER (shoot)");
        telemetry.addLine("Press START.");
        telemetry.update();
    }

    @Override
    public void start() {
        lastLoopNano = System.nanoTime();
        fieldForwardRad = odometry.getHeadingRad();
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();

        long now = System.nanoTime();
        loopMs = 0.8 * loopMs + 0.2 * (now - lastLoopNano) / 1e6;
        lastLoopNano = now;

        // ---- Sensors, once each, in dependency order ----
        odometry.update();
        ballSorter.update();
        hiveTracker.update(odometry, turret.getAngleRad(), turret.getRateRadPerSec());

        driver();
        gunner();

        aim.setAimingEnabled(aimOn);
        aim.update();          // turret + flywheel (calls shooter.update())
        checkTurretDirection();
        fire();
        feeder.update();

        lights();
        screen();

        prev1.copy(gamepad1);
        prev2.copy(gamepad2);
    }

    // =============================================================================================
    // GAMEPAD 1 -- DRIVER: drive + intake
    // =============================================================================================

    private void driver() {
        if (gamepad1.y && !prev1.y) {
            fieldCentric = !fieldCentric;
            gamepad1.rumble(150);
        }
        if (gamepad1.back && !prev1.back) {
            fieldForwardRad = odometry.getHeadingRad();   // "the way I'm facing is forward"
            gamepad1.rumble(150);
        }

        double forward = MecanumDrive.shapeStick(-gamepad1.left_stick_y);
        double left    = MecanumDrive.shapeStick(-gamepad1.left_stick_x);
        double turn    = MecanumDrive.shapeStick(-gamepad1.right_stick_x);
        double scale   = gamepad1.left_trigger > 0.5 ? RobotConstants.Drive.SLOW_MODE_SCALE : 1.0;

        if (fieldCentric) {
            drive.driveFieldCentric(forward * scale, left * scale, turn * scale,
                    Ballistics.wrapRad(odometry.getHeadingRad() - fieldForwardRad));
        } else {
            drive.driveRobotCentric(forward * scale, left * scale, turn * scale);
        }

        // Intake: hold RT = in, hold RB = spit out. (Shooting runs it on its own.)
        if (gamepad1.right_bumper)            feeder.manualIntake(-Intake.MAIN_POWER);
        else if (gamepad1.right_trigger > 0.3) feeder.manualIntake(Intake.MAIN_POWER);
        else                                  feeder.manualIntake(0);
    }

    // =============================================================================================
    // GAMEPAD 2 -- GUNNER: everything about shooting
    // =============================================================================================

    private void gunner() {
        // ---- A: auto-aim + flywheel on/off ----
        if (gamepad2.a && !prev2.a) {
            aimOn = !aimOn;
            if (!aimOn) { shotPending = false; feeder.cancelQueued(); }
            note = aimOn ? "Auto-aim ON" : "Auto-aim OFF (turret released, flywheel coasting)";
        }

        // ---- B: stop everything ----
        if (gamepad2.b && !prev2.b) {
            aimOn = false;
            shotPending = false;
            feeder.cancelQueued();
            note = "STOPPED. A turns auto-aim back on.";
        }

        // ---- X: forget the target (do this after the HIVE tips) ----
        if (gamepad2.x && !prev2.x) {
            hiveTracker.resetEstimate();
            note = "Target forgotten -- looking again";
        }

        // ---- Y: moving-shot lead on/off ----
        if (gamepad2.y && !prev2.y) {
            aim.setLeadEnabled(!aim.isLeadEnabled());
            note = aim.isLeadEnabled() ? "Lead ON (match setting)" : "Lead OFF (aims straight at it)";
        }

        // ---- Back: next page  NORMAL -> RPM TABLE -> TURRET TUNE ----
        if (gamepad2.back && !prev2.back) {
            page = (page + 1) % 3;
            note = page == PAGE_TABLE ? "RPM TABLE page: teach it what RPM scores at each distance"
                 : page == PAGE_TURRET ? "TURRET TUNE page: d-pad changes turret speed / stiffness"
                 : "Normal page";
        }

        // ---- D-pad: trims (normal), table (table page) or turret tuning (tune page) ----
        boolean up = gamepad2.dpad_up && !prev2.dpad_up;
        boolean down = gamepad2.dpad_down && !prev2.dpad_down;
        boolean leftP = gamepad2.dpad_left && !prev2.dpad_left;
        boolean rightP = gamepad2.dpad_right && !prev2.dpad_right;
        if (page != PAGE_TURRET) {
            // Up = more RPM = farther. Applies to every distance until saved into the table.
            if (up)   ShotTable.setTrimRpm(ShotTable.getTrimRpm() + RPM_TRIM_STEP);
            if (down) ShotTable.setTrimRpm(ShotTable.getTrimRpm() - RPM_TRIM_STEP);
        }
        if (page == PAGE_NORMAL) {
            if (leftP)  aimTrimDeg += AIM_TRIM_STEP_DEG;
            if (rightP) aimTrimDeg -= AIM_TRIM_STEP_DEG;
            aim.setAimTrimRad(Math.toRadians(aimTrimDeg));
        } else if (page == PAGE_TABLE) {
            if (rightP) saveTablePoint();
            if (leftP) {
                Ballistics.Solution s = aim.getSolution();
                note = ShotTable.removeNearest(s.virtualDistanceIn)
                        ? "Deleted the saved point nearest " + Math.round(s.virtualDistanceIn) + " in"
                        : "Table is already empty";
            }
        } else {
            if (up)   RobotConstants.Turret.MAX_POWER = Math.min(1.0, RobotConstants.Turret.MAX_POWER + 0.05);
            if (down) RobotConstants.Turret.MAX_POWER = Math.max(0.15, RobotConstants.Turret.MAX_POWER - 0.05);
            if (rightP) RobotConstants.Turret.KP_RATE = Math.min(10, RobotConstants.Turret.KP_RATE + 0.5);
            if (leftP)  RobotConstants.Turret.KP_RATE = Math.max(0.5, RobotConstants.Turret.KP_RATE - 0.5);
        }

        // ---- Right stick X: steer the turret by hand (lets go = auto-aim takes over) ----
        double stick = gamepad2.right_stick_x;
        aim.setManualTurretPower(Math.abs(stick) > 0.15 ? -stick * MANUAL_TURRET_POWER : 0);

        // ---- RB / LB hold: transfer up / down by hand (loading, un-jamming) ----
        if (gamepad2.right_bumper)     feeder.manualTransfer(RobotConstants.Feed.TRANSFER_POWER);
        else if (gamepad2.left_bumper) feeder.manualTransfer(-RobotConstants.Feed.TRANSFER_POWER);
        else                           feeder.manualTransfer(0);
    }

    /**
     * "The RPM right now scores from right here": save (distance, RPM) into the table and zero
     * the trim, since the table now gives that RPM at this distance by itself.
     */
    private void saveTablePoint() {
        Ballistics.Solution s = aim.getSolution();
        if (!hiveTracker.hasTarget() || s.virtualDistanceIn <= 0) {
            note = "Can't save: the HIVE is not seen";
        } else if (odometry.getSpeed() > 3) {
            note = "Can't save while moving -- stand still";
        } else if (s.flywheelRpm > RobotConstants.Shoot.MAX_FLYWHEEL_RPM) {
            note = "Can't save: over the max RPM -- move closer";
        } else {
            double d = s.virtualDistanceIn, rpm = s.flywheelRpm;
            ShotTable.add(d, rpm);
            ShotTable.setTrimRpm(0);
            gamepad2.rumble(300);
            note = String.format("SAVED %.0f in = %.0f rpm  (%d points)", d, rpm, ShotTable.size());
        }
    }

    /**
     * Catches a turret wired / flagged backwards: it pushes toward the target, yet the target gets
     * FARTHER off-centre frame after frame. A correct turret makes the error shrink.
     */
    private void checkTurretDirection() {
        if (!hiveTracker.isNewSighting()) return;
        double bearing = hiveTracker.getLastBearingDeg();
        boolean usable = aimOn && !aim.isTurretManual()
                && Math.abs(odometry.getHeadingVelRad()) < 0.3       // chassis not spinning
                && Math.abs(prevPower) > RobotConstants.Turret.KS + 0.02
                && Math.abs(prevBearing) > 4
                && Math.signum(prevPower) == Math.signum(prevBearing); // was pushing toward it
        if (usable && Math.signum(bearing) == Math.signum(prevBearing)) {
            if (Math.abs(bearing) > Math.abs(prevBearing) + 1) wrongWay++;
            else if (Math.abs(bearing) < Math.abs(prevBearing) - 1) wrongWay = Math.max(0, wrongWay - 2);
        }
        prevBearing = bearing;
        prevPower = turret.getAppliedPower();
    }

    /** RT tap = shoot when READY. LT held while tapping RT = shoot NOW (skip the aim checks). */
    private void fire() {
        boolean rtPressed = false;
        if (!rtHeld && gamepad2.right_trigger > 0.5) { rtHeld = true; rtPressed = true; }
        else if (rtHeld && gamepad2.right_trigger < 0.2) rtHeld = false;

        if (rtPressed) {
            if (!aimOn) {
                note = "Auto-aim is OFF. Press A first.";
            } else if (shotPending || feeder.isVolleyActive()) {
                shotPending = false;
                feeder.cancelQueued();
                note = "Shot cancelled.";
            } else if (gamepad2.left_trigger > 0.5) {
                // Skips the aim checks; each ball still waits for the flywheel speed.
                feeder.startVolley(RobotConstants.Feed.VOLLEY_BALLS, false);
                note = "FORCED shot (aim checks skipped)";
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
        if (ready && !wasReady) gamepad2.rumble(200);          // gunner: "you can shoot now"
        wasReady = ready;

        boolean volley = feeder.isVolleyActive();
        if (!volley && wasVolley) gamepad1.rumbleBlips(2);     // driver: "empty, go collect"
        wasVolley = volley;
    }

    // =============================================================================================
    // Lights: GP2 colour says the aim state at a glance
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
            case 3:  r = 1; g = 0.6; b = 0; break; // orange: tracking, not ready yet
            case 4:  r = 1; g = 0; b = 0; break;   // red: no target
            default: r = 0; g = 0; b = 1; break;   // blue: aim off
        }
        gamepad2.setLedColor(r, g, b, Gamepad.LED_DURATION_CONTINUOUS);
    }

    // =============================================================================================
    // Screen
    // =============================================================================================

    private void screen() {
        Ballistics.Solution s = aim.getSolution();

        // ---- Big status line ----
        String status;
        if (!aimOn)                          status = "AUTO-AIM OFF  -> GP2 A";
        else if (feeder.isRapidFiring())     status = feeder.getWaitReason().isEmpty()
                ? String.format(">>>>>  SHOOTING  ball %d  <<<<<", feeder.getVolleyBalls() + 1)
                : String.format(">>>  SHOOTING  ball %d waits for %s", feeder.getVolleyBalls() + 1,
                        feeder.getWaitReason());
        else if (aim.isReadyToFire())        status = shotPending ? "FIRING..." : "#####  READY -> RT  #####";
        else if (shotPending)                status = "RT pressed, waiting: " + aim.getReadinessText();
        else if (aim.isTurretManual())       status = "TURRET BY HAND (let go of the stick)";
        else                                 status = aim.getReadinessText();
        telemetry.addLine(status);
        if (wrongWay >= 4) {
            telemetry.addLine("!!! TURRET SEEMS TO TURN THE WRONG WAY -- press B, tell coach !!!");
        }
        telemetry.addLine();

        // ---- Aim bar: where the turret points vs where it should ----
        boolean seen = hiveTracker.hasTarget();
        double err = turret.getErrorDeg();
        telemetry.addLine(String.format("AIM  %s  %+5.1f deg", aimBar(seen ? err : Double.NaN),
                seen ? err : 0.0));

        // ---- Camera / target ----
        if (seen) {
            // Where the tag sits in the picture, up/down. The picture spans about +/-21 deg, so
            // past ~17 deg it is about to fall off the top or bottom edge.
            double el = hiveTracker.getLastElevationDeg();
            String edge = el < -17 ? "  NEAR BOTTOM EDGE" : el > 17 ? "  NEAR TOP EDGE" : "";
            telemetry.addData("HIVE  ", "%s  %.0f in  (%s, %.2f s)  pic %+.0f deg%s",
                    hiveTracker.getLastClusterName(), hiveTracker.getLastRange(),
                    hiveTracker.isSightingLive() ? "LIVE" : "remembered",
                    hiveTracker.getEstimateAgeSec(), el, edge);
        } else {
            telemetry.addData("HIVE  ", aim.isSearching() ? "searching (turret sweeping)" : "NOT SEEN");
        }
        telemetry.addData("TAGS  ", "%s  [%s]", tagsLine(), RobotConstants.alliance);

        // ---- Shot ----
        if (s.valid) {
            telemetry.addData("SHOT  ", "%3.0f in -> %4.0f rpm (%s) | now %4.0f",
                    s.virtualDistanceIn, s.flywheelRpm,
                    s.fromTable ? "TABLE" : "physics guess", shooter.getCurrentRpm());
        } else {
            telemetry.addData("SHOT  ", "%s | wheel %4.0f rpm",
                    aimOn ? s.failReason : "-", shooter.getCurrentRpm());
        }

        // ---- Moving shot ----
        double lead = s.valid ? Math.toDegrees(s.leadAngleRad) : 0;
        telemetry.addData("MOVING", "%4.1f in/s  lead %+4.1f deg %s  [Y: %s]",
                odometry.getSpeed(), lead,
                Math.abs(lead) < 0.2 ? "" : (lead > 0 ? "LEFT" : "RIGHT"),
                aim.isLeadEnabled() ? "ON" : "OFF");

        if (page == PAGE_NORMAL) {
            telemetry.addData("TRIMS ", "aim %+.1f deg %s | rpm %+.0f | table %d pts",
                    aimTrimDeg, aimTrimDeg == 0 ? "" : (aimTrimDeg > 0 ? "L" : "R"),
                    ShotTable.getTrimRpm(), ShotTable.size());
        } else if (page == PAGE_TABLE) {
            telemetry.addLine("--- RPM TABLE (Back = next page) ---");
            telemetry.addData("Here", "%.0f in  ->  %.0f rpm  (trim %+.0f)",
                    s.virtualDistanceIn, s.flywheelRpm, ShotTable.getTrimRpm());
            telemetry.addData("TABLE", ShotTable.describe());
            telemetry.addLine("1 Stand still  2 RT shoot  3 short: UP  long: DOWN");
            telemetry.addLine("4 Goes in? RIGHT = SAVE    LEFT = delete nearest");
            telemetry.addLine("Save 4-5 distances. PHOTO this page when done!");
        } else {
            telemetry.addLine("--- TURRET TUNE (Back = leave) ---");
            telemetry.addData("Speed  MAX_POWER", "%.2f  (d-pad up/down)", RobotConstants.Turret.MAX_POWER);
            telemetry.addData("Stiff  KP_RATE  ", "%.1f  (d-pad left/right)", RobotConstants.Turret.KP_RATE);
            telemetry.addLine("Wobbles = less KP. Slow to catch up = more MAX_POWER.");
        }

        telemetry.addData("TURRET", "%+6.1f deg  power %+.2f  %s",
                turret.getAngleDeg(), turret.getAppliedPower(),
                turret.isVisionFresh() ? "camera" : "estimate");
        telemetry.addData("LAST  ", feeder.getLastBurstEnd());
        String fault = shooter.getFaultText();
        if (fault != null) telemetry.addLine("!! " + fault);
        if (!note.isEmpty()) telemetry.addLine(">> " + note);
        telemetry.addLine();
        telemetry.addData("DRIVE ", "%s%s | intake %s",
                fieldCentric ? "FIELD-centric" : "ROBOT-centric",
                gamepad1.left_trigger > 0.5 ? " SLOW" : "",
                gamepad1.right_bumper ? "OUT" : gamepad1.right_trigger > 0.3 ? "IN"
                        : feeder.isRapidFiring() ? "IN (shooting)" : "off");
        telemetry.addData("SYSTEM", "loop %2.0f ms | cam %2.0f fps | odo %s | %.1f V",
                loopMs, hiveTracker.getVisionPortal().getFps(), odometry.getStatusText(),
                shooter.getBatteryVolts());
        telemetry.addLine();
        telemetry.addLine("GP2: RT shoot  LT+RT force  A aim  B stop  X forget  Y lead");
        telemetry.addLine("     RB/LB transfer  R-stick turret  d-pad trims  Back page");
        telemetry.update();
    }

    /**
     * Every tag group the camera sees right now, and whether it is being used:
     * "RED SCORING 50% USED, BLUE AUDIENCE 25% other alliance". Says exactly why a visible tag
     * is not being aimed at.
     */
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
            else if (known != null && known.alliance != RobotConstants.alliance) why = "other alliance";
            else if (c.metadata.shortName.equals(hiveTracker.getLockedClusterName())) why = "AIMING";
            else if (hiveTracker.getLockedClusterName() != null) why = "ignored (locked on other)";
            else why = "USED";
            if (sb.length() > 0) sb.append(", ");
            sb.append(String.format("%s %d%% %s", c.metadata.shortName, c.percentClusterFound, why));
        }
        if (singles > 0) sb.append(sb.length() > 0 ? ", " : "").append(singles).append(" other tag(s)");
        return sb.length() == 0 ? "none in view" : sb.toString();
    }

    /** "[---------|--*-------]": * is the target, | is where the turret points. */
    private static String aimBar(double errDeg) {
        StringBuilder b = new StringBuilder("[");
        int pos = Double.isNaN(errDeg) ? Integer.MIN_VALUE
                : (int) Math.round(-errDeg / AIM_BAR_RANGE_DEG * AIM_BAR_HALF);  // + error = target LEFT
        if (pos != Integer.MIN_VALUE) pos = Math.max(-AIM_BAR_HALF, Math.min(AIM_BAR_HALF, pos));
        for (int i = -AIM_BAR_HALF; i <= AIM_BAR_HALF; i++) {
            if (i == pos) b.append(Double.isNaN(errDeg) ? '-' : '*');
            else if (i == 0) b.append('|');
            else b.append(Double.isNaN(errDeg) ? ' ' : '-');
        }
        return b.append(']').toString();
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
