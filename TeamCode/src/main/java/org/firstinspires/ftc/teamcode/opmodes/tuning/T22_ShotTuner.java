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
            {"KV", "KP", "FILTER", "RPM STEP", "BURST", "FEED POWER", "BOOST", "BOOST KP"};
    private static final double[] RPM_STEPS = {1, 5, 10, 25, 50};
    private int rpmStepIdx = 1;   // 5 rpm per press
    private static final double DRIVE_SCALE = 0.5;

    private List<LynxModule> hubs;
    private MecanumDrive drive;
    private Odometry odometry;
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
    // Captured at the instant each ball hits the wheel, so a miss can be blamed on the right
    // thing: the aim, or the speed. Without these you are guessing which one moved.
    private final double[] recAimDeg = new double[4], recRpmErr = new double[4];
    private final double[] recSpeed = new double[4];
    private int recCount;

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        drive = new MecanumDrive(hardwareMap);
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

        // L3: lead on/off. This is the decisive test when shots while moving miss to ONE side.
        // Shoot moving with it ON, then OFF. If OFF is better, the lead is wrong (sign, size, or
        // the velocity frame). If both miss the same way, it is a static aim offset -- T23's job.
        if (gamepad1.left_stick_button && !prev.left_stick_button) {
            aim.setLeadEnabled(!aim.isLeadEnabled());
            note = aim.isLeadEnabled() ? "Lead ON" : "Lead OFF -- shots aim straight at the HIVE";
        }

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
            RobotConstants.Feed.WAIT_FOR_RECOVERY = false;
            RobotConstants.Feed.TRANSFER_POWER = 1.0;
            note = "Reset to ApexTeleOp values, FAST burst, feed 100%";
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
            default: RobotConstants.Shoot.KP_RECOVER =
                    Math.max(0, RobotConstants.Shoot.KP_RECOVER + dir * 0.0001); break;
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
            note = String.format("SAVED %.0f in = %.0f rpm", s.tableDistanceIn, s.flywheelRpm);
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
            // Snapshot the moment of release.
            int j = recCount % recMs.length;
            recAimDeg[j] = turret.getErrorDeg();
            recRpmErr[j] = rpm - target;
            recSpeed[j] = odometry.getSpeed();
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

    private void screen() {
        Ballistics.Solution s = aim.getSolution();
        String status;
        if (!aimOn) status = "AIM OFF -> CROSS";
        else if (feeder.isRapidFiring()) status = ">>> SHOOTING <<<";
        else if (aim.isReadyToFire()) status = shotPending ? "FIRING..." : "#### READY -> R2 ####";
        else status = (shotPending ? "R2 waiting: " : "") + aim.getReadinessText();
        telemetry.addLine(status);
        telemetry.addData("HIVE    ", hiveTracker.hasTarget()
                ? String.format("%.0f in from camera  %s", s.tableDistanceIn > 0 ? s.tableDistanceIn
                        : hiveTracker.getLastRange(), hiveTracker.isSightingLive() ? "LIVE" : "remembered")
                : "NOT SEEN [" + RobotConstants.alliance + "]");
        telemetry.addData("RPM     ", "want %4.0f (trim %+.0f) | now %4.0f | err %+4.0f",
                shooter.getTargetRpm(), ShotTable.getTrimRpm(), shooter.getCurrentRpm(),
                shooter.getCurrentRpm() - shooter.getTargetRpm());
        telemetry.addData("POWER   ", "%.3f = F %.3f + P %+.3f   %.1f V", shooter.getPower(),
                shooter.getFfPower(), shooter.getPPower(), shooter.getBatteryVolts());
        telemetry.addLine("--- EACH BALL AS IT LEFT (newest first) ---");
        telemetry.addLine("  aim = turret error, rpm = how far off speed, in/s = robot speed");
        if (recCount == 0) telemetry.addLine("  (shoot to measure)");
        for (int k = 0; k < Math.min(recCount, recMs.length); k++) {
            int i = (recCount - 1 - k) % recMs.length;
            telemetry.addLine(String.format(
                    "  aim %+4.1f deg | rpm %+4.0f | %3.0f in/s | dropped %4.0f, back %4.0f ms",
                    recAimDeg[i], recRpmErr[i], recSpeed[i], recDrop[i], recMs[i]));
        }
        telemetry.addData("LAST    ", feeder.getLastBurstEnd());
        telemetry.addLine("--- SETTINGS (CIRCLE pick, TRIANGLE up, SQUARE down) ---");
        String[] vals = {String.format("%.6f", RobotConstants.Shoot.KV),
                String.format("%.5f", RobotConstants.Shoot.KP),
                String.format("%.2f per loop", RobotConstants.Shoot.RPM_FILTER),
                String.format("%.0f rpm per D-pad press", RPM_STEPS[rpmStepIdx]),
                RobotConstants.Feed.WAIT_FOR_RECOVERY ? "ACCURATE (waits for wheel)" : "FAST (non-stop)",
                String.format("%.0f%%", 100 * RobotConstants.Feed.TRANSFER_POWER),
                RobotConstants.Shoot.RECOVERY_BOOST ? "ON" : "off",
                String.format("%.4f", RobotConstants.Shoot.KP_RECOVER)};
        for (int i = 0; i < NAMES.length; i++) {
            telemetry.addLine(String.format("%s %-10s %s", i == sel ? ">>" : "  ", NAMES[i], vals[i]));
        }
        telemetry.addLine(String.format("--- RPM TABLE (D-pad UP/DOWN %.0f rpm, RIGHT save, LEFT delete) ---",
                RPM_STEPS[rpmStepIdx]));
        telemetry.addLine("  " + ShotTable.describe());
        telemetry.addLine(String.format("  curve fitted to %d points: launch %.1f deg (more points = better)",
                ShotTable.size(), ShotTable.lastFittedPitchDeg()));
        telemetry.addLine("  paste: RPM_TABLE = " + ShotTable.asJava() + ";");
        telemetry.addLine(String.format("  paste: KV = %.6f; KP = %.5f; RPM_FILTER = %.2f;",
                RobotConstants.Shoot.KV, RobotConstants.Shoot.KP, RobotConstants.Shoot.RPM_FILTER));
        telemetry.addLine(String.format("  paste: %s, feed %.0f%%, boost %s %.4f",
                RobotConstants.Feed.WAIT_FOR_RECOVERY ? "ACCURATE" : "FAST",
                100 * RobotConstants.Feed.TRANSFER_POWER,
                RobotConstants.Shoot.RECOVERY_BOOST ? "ON" : "off", RobotConstants.Shoot.KP_RECOVER));
        // The lead, spelled out. A one-sided miss while moving is a LEAD problem, and this is
        // the line that tells you which way it is leading and whether that is the way you moved.
        double leadDeg = s.valid ? Math.toDegrees(s.leadAngleRad) : 0;
        telemetry.addData("MOVING  ", "%4.1f in/s | lead %+4.1f deg %s | %s",
                odometry.getSpeed(), leadDeg,
                Math.abs(leadDeg) < 0.3 ? "--" : (leadDeg > 0 ? "LEFT" : "RIGHT"),
                aim.isLeadEnabled() ? "lead ON (L3)" : "lead OFF (L3)");
        telemetry.addData("Vel frame", odometry.getVelocityFrameText());
        telemetry.addData("INTAKE  ", intakeOn ? "ON (R1)" : "off (R1)");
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
