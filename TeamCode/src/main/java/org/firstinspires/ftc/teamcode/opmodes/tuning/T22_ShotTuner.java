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
import org.firstinspires.ftc.teamcode.vision.HiveTracker;

import java.util.List;

/**
 * T22 -- SHOT TUNER: flywheel PIDF + RPM for each distance from the HIVE, with real shots.
 * Auto-aim runs exactly as in APEX TeleOp; the RPM comes from the table for the distance the
 * camera measures, and you nudge it until the balls go in, then SAVE.
 *
 * <h2>Gamepad 1 (one person does everything)</h2>
 * <pre>
 *   Sticks          drive (half speed, for small moves)
 *   R2 (tap)        SHOOT ALL (waits for READY)     L2 + R2   shoot now, no aim check
 *   R1 (click)      intake on/off (transfer 40%)    L1 hold   intake + transfer backward
 *   Cross           auto-aim + flywheel on/off
 *   D-pad up/down   RPM +/- the RPM STEP setting    D-pad right  SAVE  (distance = RPM)
 *   D-pad left      delete the saved point nearest here
 *   Circle          pick a setting                  Triangle / Square  setting up / down
 *   Share           PIDF + burst back to ApexTeleOp / default values
 * </pre>
 * Settings: KV, KP, FILTER (the ApexTeleOp flywheel loop), RPM STEP (1/5/10/25/50 per D-pad
 * press), BURST (FAST = non-stop, ACCURATE = each ball waits for the wheel), FEED POWER (volley
 * belt speed: slower = more time for the wheel between balls), BOOST + BOOST KP (extra push only
 * while the wheel is knocked down by a ball).
 * <pre>
 * </pre>
 */
@TeleOp(name = "T22 Shot Tuner (PIDF + RPM by distance)", group = "Test")
public class T22_ShotTuner extends OpMode {

    private static final String[] NAMES =
            {"KV", "KP", "FILTER", "RPM STEP", "BURST", "FEED POWER", "BOOST", "BOOST KP",
             "T.KS", "T.KP_RATE", "T.TOL", "T.RESUME", "T.MAXPWR", "DECIMATE", "YAW ZERO",
             "MIN CLUSTER%", "FREEZE AIM"};
    private static final double[] RPM_STEPS = {1, 5, 10, 25, 50};
    private int rpmStepIdx = 1;   // 5 rpm per press
    private static final double DRIVE_SCALE = 0.5;

    private List<LynxModule> hubs;
    private MecanumDrive drive;
    private Odometry odometry;
    private double loopMs;
    private long lastLoopNano;
    private Turret turret;
    private Shooter shooter;
    private BallSorter ballSorter;
    private HiveTracker hiveTracker;
    private AimController aim;
    private Feeder feeder;
    private final Gamepad prev = new Gamepad();

    private boolean aimOn = true, intakeOn = false, shotPending = false;
    private int sel = 0;
    private String note = "";
    private final boolean[] rt = new boolean[1];

    // Per-ball drop / recovery.
    private boolean inDip;
    private long dipStartNano;
    private double dipMin, dipTarget;
    private final double[] recMs = new double[4], recDrop = new double[4];
    private int recCount;

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        drive = new MecanumDrive(hardwareMap);
        // T22 reads MAX_POWER and lets you tune it live, but never used to RESET it -- so if APEX
        // TeleOp 2.0 or TIP AUTO ran first and its stop() was skipped, T22 silently inherited 0.40
        // or 0.45 and you were tuning against a turret that was not the committed one.
        RobotConstants.Turret.MAX_POWER = RobotConstants.Turret.MATCH_MAX_POWER;

        odometry = new Odometry(hardwareMap);
        turret = new Turret(hardwareMap);
        shooter = new Shooter(hardwareMap);
        ballSorter = new BallSorter(hardwareMap);
        hiveTracker = new HiveTracker(hardwareMap);
        aim = new AimController(odometry, hiveTracker, turret, shooter, ballSorter);
        feeder = new Feeder(hardwareMap, shooter);
        feeder.setAimGate(aim::isAimedForShot);
        turret.zeroHere();
        aim.setAssumedBall(BallType.POLLEN);
        aim.setSearchCentreRad(0);
        aim.setPreSpinRpm(RobotConstants.Shoot.DEFAULT_RPM);
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
        telemetry.setMsTransmissionInterval(100);
        hiveTracker.setManualExposure();
    }

    @Override
    public void init_loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        odometry.update();
        hiveTracker.update(odometry, turret.getAngleRad());
        if (gamepad1.b || gamepad2.b) RobotConstants.alliance = RobotConstants.Alliance.RED;
        if (gamepad1.x || gamepad2.x) RobotConstants.alliance = RobotConstants.Alliance.BLUE;
        telemetry.addLine("T22 SHOT TUNER");
        telemetry.addLine(String.format(">>> ALLIANCE: %s <<<   (CIRCLE = RED, SQUARE = BLUE)",
                RobotConstants.alliance));
        telemetry.addLine("Turret STRAIGHT FORWARD, robot still, then START.");
        telemetry.addData("HIVE", hiveTracker.hasTarget()
                ? String.format("SEEN %.0f in", hiveTracker.getLastRange()) : "not seen yet");
        telemetry.update();
    }

    @Override
    public void loop() {
        long nowNano = System.nanoTime();
        if (lastLoopNano != 0) loopMs = 0.9 * loopMs + 0.1 * (nowNano - lastLoopNano) / 1e6;
        lastLoopNano = nowNano;
        for (LynxModule hub : hubs) hub.clearBulkCache();
        odometry.update();
        ballSorter.update();
        hiveTracker.update(odometry, turret.getAngleRad(), turret.getRateRadPerSec());

        buttons();

        drive.driveRobotCentric(
                MecanumDrive.shapeStick(-gamepad1.left_stick_y) * DRIVE_SCALE,
                MecanumDrive.shapeStick(-gamepad1.left_stick_x) * DRIVE_SCALE,
                MecanumDrive.shapeStick(-gamepad1.right_stick_x) * DRIVE_SCALE);

        aim.setAimingEnabled(aimOn);
        aim.update();

        if (shotPending && aim.isReadyToFire()) {
            shotPending = false;
            feeder.startVolley(RobotConstants.Feed.VOLLEY_BALLS);
        }
        double transfer = 0, intake = 0;
        if (gamepad1.left_bumper) {
            intake = -Intake.MAIN_POWER;
            transfer = -RobotConstants.Feed.TRANSFER_WITH_INTAKE_POWER;
        } else if (intakeOn) {
            intake = Intake.MAIN_POWER;
            transfer = shotPending ? 0 : RobotConstants.Feed.TRANSFER_WITH_INTAKE_POWER;
        }
        feeder.manualIntake(intake);
        feeder.manualTransfer(transfer);
        feeder.update();

        measure();
        screen();
        prev.copy(gamepad1);
    }

    private static boolean click(float trigger, boolean[] held) {
        if (!held[0] && trigger > 0.5) { held[0] = true; return true; }
        if (held[0] && trigger < 0.2) held[0] = false;
        return false;
    }

    private void buttons() {
        if (gamepad1.a && !prev.a) {
            aimOn = !aimOn;
            if (!aimOn) { shotPending = false; feeder.cancelQueued(); }
        }
        if (gamepad1.right_bumper && !prev.right_bumper) intakeOn = !intakeOn;

        if (click(gamepad1.right_trigger, rt)) {
            if (!aimOn) note = "Aim is OFF -- press CROSS";
            else if (shotPending || feeder.isVolleyActive()) {
                shotPending = false; feeder.cancelQueued(); note = "Shot cancelled";
            } else if (gamepad1.left_trigger > 0.5) {
                feeder.startVolley(RobotConstants.Feed.VOLLEY_BALLS, false); note = "FORCED shot";
            } else { shotPending = true; note = ""; }
        }

        if (gamepad1.dpad_up && !prev.dpad_up) ShotTable.setTrimRpm(ShotTable.getTrimRpm() + RPM_STEPS[rpmStepIdx]);
        if (gamepad1.dpad_down && !prev.dpad_down) ShotTable.setTrimRpm(ShotTable.getTrimRpm() - RPM_STEPS[rpmStepIdx]);
        Ballistics.Solution s = aim.getSolution();
        if (gamepad1.dpad_right && !prev.dpad_right) save(s);
        if (gamepad1.dpad_left && !prev.dpad_left) {
            note = ShotTable.removeNearest(s.tableDistanceIn)
                    ? "Deleted the point nearest " + Math.round(s.tableDistanceIn) + " in"
                    : "Table is already empty";
        }

        // Freeze the aim for the whole burst so all four balls leave on the same line.
        aim.setAimLocked(feeder.isVolleyActive());
        // START = pin / unpin the CELL we are shooting at, so the two CELLs cannot swap mid-test.
        //
        // NOT L1: that is held to reverse the intake (line ~145), so every jam-clearing press was
        // also silently pinning the tracker. Once pinned, HiveTracker rejects every other cluster,
        // so after a tip the turret stares at the dead CELL and the screen reads "NO HIVE" while
        // the robot is pointed straight at a perfectly good one.
        if (gamepad1.start && !prev.start) {
            if (hiveTracker.getPinnedClusterName() != null) {
                hiveTracker.lockCluster(null);
                note = "CELL unpinned -- it can choose again";
            } else if (hiveTracker.getLockedClusterName() != null) {
                hiveTracker.lockCluster(hiveTracker.getLockedClusterName());
                note = "PINNED to " + hiveTracker.getLockedClusterName();
            } else {
                note = "No CELL seen yet -- point at it first";
            }
        }
        if (gamepad1.touchpad && !prev.touchpad) page = (page + 1) % PAGES.length;
        if (gamepad1.b && !prev.b) sel = (sel + 1) % NAMES.length;
        if (gamepad1.y && !prev.y) change(+1);
        if (gamepad1.x && !prev.x) change(-1);
        if (gamepad1.back && !prev.back) {
            RobotConstants.Shoot.KV = 0.000373;
            RobotConstants.Shoot.KP = 0.00030;
            RobotConstants.Shoot.KI = 0.0;
            RobotConstants.Shoot.RPM_FILTER = 0.6;
            RobotConstants.Shoot.RECOVERY_BOOST = false;
            RobotConstants.Shoot.KP_RECOVER = 0.0008;
            RobotConstants.Feed.WAIT_FOR_RECOVERY = true;    // match the committed default
            RobotConstants.Turret.MAX_POWER = RobotConstants.Turret.MATCH_MAX_POWER;
            RobotConstants.Turret.FREEZE_AIM_DURING_VOLLEY = false;
            RobotConstants.Feed.TRANSFER_POWER = 1.0;
            note = "Reset to committed values, ACCURATE burst, no freeze, feed 100%";
        }
    }

    private void change(int dir) {
        switch (sel) {
            case 0: RobotConstants.Shoot.KV = Math.max(0, RobotConstants.Shoot.KV + dir * 0.000002); break;
            case 1: RobotConstants.Shoot.KP = Math.max(0, RobotConstants.Shoot.KP + dir * 0.00002); break;
            case 2: RobotConstants.Shoot.RPM_FILTER =
                    Math.max(0, Math.min(0.95, RobotConstants.Shoot.RPM_FILTER + dir * 0.05)); break;
            case 3: rpmStepIdx = Math.max(0, Math.min(RPM_STEPS.length - 1, rpmStepIdx + dir)); break;
            case 4: RobotConstants.Feed.WAIT_FOR_RECOVERY = !RobotConstants.Feed.WAIT_FOR_RECOVERY; break;
            case 5: RobotConstants.Feed.TRANSFER_POWER =
                    Math.max(0.3, Math.min(1.0, RobotConstants.Feed.TRANSFER_POWER + dir * 0.05)); break;
            case 6: RobotConstants.Shoot.RECOVERY_BOOST = !RobotConstants.Shoot.RECOVERY_BOOST; break;
            case 7: RobotConstants.Shoot.KP_RECOVER =
                    Math.max(0, RobotConstants.Shoot.KP_RECOVER + dir * 0.0001); break;
            // ---- TURRET, live on the robot ----
            // KS is the floor of every commanded power. Too low and the turret stalls short of
            // the target; too high and parked noise can nudge it. Real breakaway measured 0.158.
            // KS must stay BELOW MAX_POWER. If it ever reaches it, rateToPower returns at least KS,
            // the clip to MAX_POWER drops it back, and powerToRate then reads 0 -- so the turret is
            // either driven with the angle estimate frozen (soft limits go blind) or commanded a
            // power under its 0.158 breakaway forever, which kills aiming AND the search sweep.
            case 8: RobotConstants.Turret.KS = Math.max(0.05,
                    Math.min(Math.min(0.50, RobotConstants.Turret.MAX_POWER - 0.02),
                            RobotConstants.Turret.KS + dir * 0.005)); break;
            case 9: RobotConstants.Turret.KP_RATE =
                    Math.max(0.5, Math.min(6.0, RobotConstants.Turret.KP_RATE + dir * 0.25)); break;
            // Widening the parked band has to widen RESUME with it. Turret.update() parks for any
            // |error| <= TOLERANCE while isOnTarget() needs |error| < RESUME once parked, so any
            // error between the two is BOTH parked and not-on-target: the turret refuses to move
            // and refuses to fire. That is the exact deadlock this team already lost field time to,
            // and case 11 only guarded it from the RESUME side.
            case 10:
                RobotConstants.Turret.TOLERANCE_RAD = Math.toRadians(Math.max(0.5, Math.min(5.0,
                        Math.toDegrees(RobotConstants.Turret.TOLERANCE_RAD) + dir * 0.25)));
                RobotConstants.Turret.RESUME_RAD = Math.max(RobotConstants.Turret.RESUME_RAD,
                        RobotConstants.Turret.TOLERANCE_RAD + Math.toRadians(0.5));
                break;
            // RESUME must stay clear of TOLERANCE or the two thresholds invert and it chatters.
            case 11: RobotConstants.Turret.RESUME_RAD = Math.toRadians(Math.max(
                    Math.toDegrees(RobotConstants.Turret.TOLERANCE_RAD) + 0.5, Math.min(8.0,
                    Math.toDegrees(RobotConstants.Turret.RESUME_RAD) + dir * 0.25))); break;
            // Floor is KS + 0.02, not a flat 0.15: with KS now 0.180 (above the measured 0.158
            // breakaway) a 0.15 ceiling would clip every command below breakaway and the turret
            // would stop moving entirely -- aiming and the recovery sweep both.
            case 12: RobotConstants.Turret.MAX_POWER =
                    Math.max(Math.max(0.15, RobotConstants.Turret.KS + 0.02),
                            Math.min(1.0, RobotConstants.Turret.MAX_POWER + dir * 0.05)); break;
            // LIVE. Watch the fps line move as you change it -- that is the whole point.
            case 13:
                RobotConstants.Camera.DECIMATION =
                        Math.max(1, Math.min(8, RobotConstants.Camera.DECIMATION + dir));
                hiveTracker.setDecimation(RobotConstants.Camera.DECIMATION);
                break;
            // Park square on to the HIVE's metal frame and adjust until ANGLE reads 0.
            case 14: RobotConstants.Camera.YAW_OFFSET_DEG =
                    Math.max(-30, Math.min(30, RobotConstants.Camera.YAW_OFFSET_DEG + dir * 0.5)); break;
            case 15: RobotConstants.Hive.MIN_PERCENT_CLUSTER_FOUND =
                    Math.max(10, Math.min(100, RobotConstants.Hive.MIN_PERCENT_CLUSTER_FOUND + dir * 5)); break;
            // Hold the aim + RPM still for a whole volley. Live here so it can be tried with a
            // button instead of a rebuild -- three changes went out together on 2026-12-15 and it
            // got worse, and there was no way to tell which one from the field.
            default: RobotConstants.Turret.FREEZE_AIM_DURING_VOLLEY =
                    !RobotConstants.Turret.FREEZE_AIM_DURING_VOLLEY; break;
        }
    }

    private void save(Ballistics.Solution s) {
        if (!hiveTracker.hasTarget() || s.tableDistanceIn <= 0) note = "Can't save: HIVE not seen";
        else if (odometry.getSpeed() > 3) note = "Can't save while moving -- stand still";
        else if (s.flywheelRpm > RobotConstants.Shoot.MAX_FLYWHEEL_RPM) note = "Over max RPM -- move closer";
        else {
            ShotTable.add(s.tableDistanceIn, s.flywheelRpm);
            ShotTable.setTrimRpm(0);
            gamepad1.rumble(300);
            int pct = hiveTracker.getLastPercentFound();
            note = String.format("SAVED %.0f in @ %+.0f deg = %.0f rpm (%d pts, tags %d%%)%s",
                    s.tableDistanceIn, ShotTable.getCurrentYawDeg(), s.flywheelRpm,
                    ShotTable.size(), pct,
                    pct < 75 ? "  <<< ONLY " + pct + "% OF THE CLUSTER -- ANGLE IS UNRELIABLE" : "");
        }
    }

    /** A ball: the wheel was at speed and fell 100+ below target. Time how long to get back. */
    private void measure() {
        double target = shooter.getTargetRpm();
        if (target <= 0) return;
        double rpm = shooter.getCurrentRpm();
        long now = System.nanoTime();
        if (!inDip && target - rpm > 100) {
            inDip = true; dipStartNano = now; dipMin = rpm; dipTarget = target;
        } else if (inDip) {
            dipMin = Math.min(dipMin, rpm);
            if (Math.abs(rpm - dipTarget) < 40 || (now - dipStartNano) > 2_000_000_000L) {
                inDip = false;
                int i = recCount % recMs.length;
                recMs[i] = (now - dipStartNano) / 1e6;
                recDrop[i] = dipTarget - dipMin;
                recCount++;
            }
        }
    }

    /** TOUCHPAD cycles these. A Driver Hub screen fits about 10 lines, not 36. */
    private static final String[] PAGES = {"SHOOT", "TUNE", "SAVE"};
    private int page = 0;

    private void screen() {
        Ballistics.Solution s = aim.getSolution();
        double dist = s.tableDistanceIn > 0 ? s.tableDistanceIn : hiveTracker.getLastRange();
        boolean seen = hiveTracker.hasTarget();

        String status;
        if (!aimOn) status = "AIM OFF -- press CROSS";
        else if (feeder.isRapidFiring()) status = ">>> SHOOTING <<<";
        else if (aim.isReadyToFire()) status = shotPending ? "FIRING..." : "##### READY -- R2 #####";
        else if (!seen) status = "NO HIVE -- point the robot at it";
        else if (!turret.isHolding()) status = "turret still moving...";
        else status = (shotPending ? "R2 waiting: " : "") + aim.getReadinessText();

        telemetry.addLine(status);
        telemetry.addLine(String.format("[%s]   touchpad = next page", PAGES[page]));

        if (page == 0) {
            telemetry.addLine();
            telemetry.addData("ANGLE ", seen ? String.format("%+.0f deg%s", hiveTracker.getLastYawDeg(),
                    hiveTracker.isSightingLive() ? "" : "   (REMEMBERED)") : "--");
            telemetry.addData("DIST  ", seen ? String.format("%.0f in", dist) : "--");
            telemetry.addData("RPM   ", "%.0f%s", shooter.getTargetRpm(),
                    ShotTable.getTrimRpm() != 0
                            ? String.format("   (trim %+.0f)", ShotTable.getTrimRpm()) : "");
            telemetry.addData("wheel ", "%.0f   (%+.0f off)", shooter.getCurrentRpm(),
                    shooter.getCurrentRpm() - shooter.getTargetRpm());
            telemetry.addLine();
            telemetry.addLine(String.format("UP/DOWN = rpm %.0f     RIGHT = SAVE",
                    RPM_STEPS[rpmStepIdx]));
            telemetry.addData("saved ", "%d points", ShotTable.size());
            telemetry.addData("tags  ", "%d%% of the cluster seen", hiveTracker.getLastPercentFound());
            telemetry.addData("CELL  ", "%s   (START = pin/unpin)",
                    hiveTracker.getPinnedClusterName() != null
                            ? "PINNED " + hiveTracker.getPinnedClusterName()
                            : (hiveTracker.getLockedClusterName() == null ? "--"
                                    : hiveTracker.getLockedClusterName() + " (free)"));
        } else if (page == 1) {
            telemetry.addLine("CIRCLE = pick,  TRIANGLE/SQUARE = change");
            String[] vals = {String.format("%.6f", RobotConstants.Shoot.KV),
                    String.format("%.5f", RobotConstants.Shoot.KP),
                    String.format("%.2f", RobotConstants.Shoot.RPM_FILTER),
                    String.format("%.0f rpm", RPM_STEPS[rpmStepIdx]),
                    RobotConstants.Feed.WAIT_FOR_RECOVERY ? "ACCURATE" : "FAST",
                    String.format("%.0f%%", 100 * RobotConstants.Feed.TRANSFER_POWER),
                    RobotConstants.Shoot.RECOVERY_BOOST ? "ON" : "off",
                    String.format("%.4f", RobotConstants.Shoot.KP_RECOVER),
                    String.format("%.3f", RobotConstants.Turret.KS),
                    String.format("%.2f", RobotConstants.Turret.KP_RATE),
                    String.format("%.2f deg", Math.toDegrees(RobotConstants.Turret.TOLERANCE_RAD)),
                    String.format("%.2f deg", Math.toDegrees(RobotConstants.Turret.RESUME_RAD)),
                    String.format("%.2f", RobotConstants.Turret.MAX_POWER),
                    String.format("%.0f", RobotConstants.Camera.DECIMATION),
                    String.format("%+.1f deg", RobotConstants.Camera.YAW_OFFSET_DEG),
                    String.format("%d%%", RobotConstants.Hive.MIN_PERCENT_CLUSTER_FOUND),
                    RobotConstants.Turret.FREEZE_AIM_DURING_VOLLEY ? "ON" : "off"};
            // Only a window around the cursor, so the list never runs off the screen.
            int lo = Math.max(0, Math.min(sel - 3, NAMES.length - 7));
            for (int i = lo; i < Math.min(NAMES.length, lo + 7); i++) {
                telemetry.addLine(String.format("%s %-9s %s", i == sel ? ">>" : "  ", NAMES[i], vals[i]));
            }
            telemetry.addData("SPEED ", "cam %.0f fps | loop %.0f ms",
                    hiveTracker.getVisionPortal().getFps(), loopMs);
        } else {
            telemetry.addLine("PHOTOGRAPH THIS PAGE");
            telemetry.addLine(ShotTable.describe());
            telemetry.addLine();
            telemetry.addLine("RPM_TABLE = " + ShotTable.asJava() + ";");
            telemetry.addLine(String.format("Turret KS=%.3f KP=%.2f TOL=%.2f RES=%.2f MAXP=%.2f",
                    RobotConstants.Turret.KS, RobotConstants.Turret.KP_RATE,
                    Math.toDegrees(RobotConstants.Turret.TOLERANCE_RAD),
                    Math.toDegrees(RobotConstants.Turret.RESUME_RAD), RobotConstants.Turret.MAX_POWER));
            telemetry.addLine(String.format("Shoot KV=%.6f KP=%.5f FILT=%.2f BOOST=%s %.4f",
                    RobotConstants.Shoot.KV, RobotConstants.Shoot.KP, RobotConstants.Shoot.RPM_FILTER,
                    RobotConstants.Shoot.RECOVERY_BOOST ? "ON" : "off", RobotConstants.Shoot.KP_RECOVER));
            telemetry.addLine(String.format("Cam DEC=%.0f YAW_OFF=%+.1f | %.0f fps",
                    RobotConstants.Camera.DECIMATION, RobotConstants.Camera.YAW_OFFSET_DEG,
                    hiveTracker.getVisionPortal().getFps()));
        }
        if (!note.isEmpty()) telemetry.addLine(">> " + note);
        telemetry.update();
    }

    @Override
    public void stop() {
        drive.stop();
        feeder.cancelQueued();
        feeder.manualIntake(0);
        feeder.manualTransfer(0);
        aim.setAimingEnabled(false);
        turret.stop();
        shooter.stop();
        hiveTracker.close();
    }
}
