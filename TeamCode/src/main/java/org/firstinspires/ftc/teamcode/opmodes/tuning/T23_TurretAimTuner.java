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
import org.firstinspires.ftc.teamcode.util.AimOffsetTable;
import org.firstinspires.ftc.teamcode.util.BallType;
import org.firstinspires.ftc.teamcode.util.Ballistics;
import org.firstinspires.ftc.teamcode.util.ShotTable;
import org.firstinspires.ftc.teamcode.vision.HiveTracker;

import java.util.List;

/**
 * T23 -- TURRET AIM TUNER, with real shots. Fixes "the turret is a bit off": the shooter does
 * not point exactly where the camera points, and by a different amount at different distances.
 * Shoot, nudge the aim left/right until the balls go in the middle, SAVE that offset for this
 * distance. Also tunes how the turret moves (speed, stop zone).
 *
 * <h2>Gamepad 1 (one person does everything)</h2>
 * <pre>
 *   Sticks          drive (half speed)
 *   R2 (tap)        SHOOT ALL (waits for READY)     L2 + R2   shoot now, no aim check
 *   R1 (click)      intake on/off (transfer 40%)    L1 hold   intake + transfer backward
 *   Cross           auto-aim + flywheel on/off      L3        moving-shot lead on/off
 *   D-pad left/right  aim 0.5 deg LEFT / RIGHT
 *   D-pad up        SAVE the aim offset for this distance
 *   D-pad down      delete the saved point nearest here
 *   Circle          pick a turret setting           Triangle / Square  setting up / down
 *   Share           turret settings back to default
 * </pre>
 */
@TeleOp(name = "T23 Turret Aim Tuner (shoots)", group = "Test")
public class T23_TurretAimTuner extends OpMode {

    private static final double DRIVE_SCALE = 0.5;
    private static final double TRIM_STEP_DEG = 0.5;
    private static final String[] NAMES = {"SPEED (KP)", "MAX POWER", "STOP ZONE deg", "RESTART deg"};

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
    private double trimDeg = 0;
    private int sel = 0;
    private String note = "";
    private final boolean[] rt = new boolean[1];
    private double worstErrDeg;       // biggest aim error in the last 2 s while locked
    private long worstWindowNano;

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
        telemetry.addLine("T23 TURRET AIM TUNER");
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

        aim.setAimTrimRad(Math.toRadians(trimDeg));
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

        long now = System.nanoTime();
        if (now - worstWindowNano > 2_000_000_000L) { worstWindowNano = now; worstErrDeg = 0; }
        if (hiveTracker.isSightingLive() && turret.isVisionFresh()) {
            worstErrDeg = Math.max(worstErrDeg, Math.abs(turret.getErrorDeg()));
        }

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
        if (gamepad1.left_stick_button && !prev.left_stick_button) aim.setLeadEnabled(!aim.isLeadEnabled());

        if (click(gamepad1.right_trigger, rt)) {
            if (!aimOn) note = "Aim is OFF -- press CROSS";
            else if (shotPending || feeder.isVolleyActive()) {
                shotPending = false; feeder.cancelQueued(); note = "Shot cancelled";
            } else if (gamepad1.left_trigger > 0.5) {
                feeder.startVolley(RobotConstants.Feed.VOLLEY_BALLS, false); note = "FORCED shot";
            } else { shotPending = true; note = ""; }
        }

        if (gamepad1.dpad_left && !prev.dpad_left) trimDeg += TRIM_STEP_DEG;
        if (gamepad1.dpad_right && !prev.dpad_right) trimDeg -= TRIM_STEP_DEG;

        double dist = distance();
        if (gamepad1.dpad_up && !prev.dpad_up) {
            if (!hiveTracker.hasTarget() || dist <= 0) note = "Can't save: HIVE not seen";
            else {
                double total = AimOffsetTable.degAt(dist) + trimDeg;   // what scored
                AimOffsetTable.add(dist, total);
                trimDeg = 0;
                gamepad1.rumble(300);
                note = String.format("SAVED %.0f in = %+.1f deg", dist, total);
            }
        }
        if (gamepad1.dpad_down && !prev.dpad_down) {
            note = AimOffsetTable.removeNearest(dist)
                    ? "Deleted the point nearest " + Math.round(dist) + " in" : "Table is already empty";
        }

        if (gamepad1.b && !prev.b) sel = (sel + 1) % NAMES.length;
        if (gamepad1.y && !prev.y) change(+1);
        if (gamepad1.x && !prev.x) change(-1);
        if (gamepad1.back && !prev.back) {
            RobotConstants.Turret.KP_RATE = 2.5;
            RobotConstants.Turret.MAX_POWER = 0.3;
            RobotConstants.Turret.TOLERANCE_RAD = Math.toRadians(1.5);
            RobotConstants.Turret.RESUME_RAD = Math.toRadians(3.0);
            note = "Turret settings back to default";
        }
    }

    private double distance() {
        Ballistics.Solution s = aim.getSolution();
        return s.tableDistanceIn > 0 ? s.tableDistanceIn : hiveTracker.getLastRange();
    }

    private void change(int dir) {
        switch (sel) {
            case 0:
                RobotConstants.Turret.KP_RATE = clip(RobotConstants.Turret.KP_RATE + dir * 0.25, 0.5, 8);
                break;
            case 1:
                RobotConstants.Turret.MAX_POWER = clip(RobotConstants.Turret.MAX_POWER + dir * 0.05, 0.15, 1.0);
                break;
            case 2: {
                double d = clip(Math.toDegrees(RobotConstants.Turret.TOLERANCE_RAD) + dir * 0.25, 0.25, 5);
                RobotConstants.Turret.TOLERANCE_RAD = Math.toRadians(d);
                if (RobotConstants.Turret.RESUME_RAD < RobotConstants.Turret.TOLERANCE_RAD + Math.toRadians(0.5))
                    RobotConstants.Turret.RESUME_RAD = RobotConstants.Turret.TOLERANCE_RAD + Math.toRadians(0.5);
                break;
            }
            default: {
                double d = Math.toDegrees(RobotConstants.Turret.RESUME_RAD) + dir * 0.25;
                d = clip(d, Math.toDegrees(RobotConstants.Turret.TOLERANCE_RAD) + 0.5, 8);
                RobotConstants.Turret.RESUME_RAD = Math.toRadians(d);
                break;
            }
        }
    }

    private static double clip(double v, double lo, double hi) { return Math.max(lo, Math.min(hi, v)); }

    /** "[-----|--*----]": * is the target, | is where the turret points. */
    private static String aimBar(double errDeg) {
        int half = 12;
        int pos = (int) Math.round(-errDeg / 6.0 * half);   // + error = target LEFT
        pos = Math.max(-half, Math.min(half, pos));
        StringBuilder b = new StringBuilder("[");
        for (int i = -half; i <= half; i++) b.append(i == pos ? '*' : i == 0 ? '|' : '-');
        return b.append(']').toString();
    }

    private void screen() {
        Ballistics.Solution s = aim.getSolution();
        double dist = distance();
        String status;
        if (!aimOn) status = "AIM OFF -> CROSS";
        else if (feeder.isRapidFiring()) status = ">>> SHOOTING <<<";
        else if (aim.isReadyToFire()) status = shotPending ? "FIRING..." : "#### READY -> R2 ####";
        else status = (shotPending ? "R2 waiting: " : "") + aim.getReadinessText();
        telemetry.addLine(status);
        telemetry.addData("HIVE    ", hiveTracker.hasTarget()
                ? String.format("%.0f in  bearing %+.1f deg  %s", dist, hiveTracker.getLastBearingDeg(),
                        hiveTracker.isSightingLive() ? "LIVE" : "remembered")
                : "NOT SEEN [" + RobotConstants.alliance + "]");
        telemetry.addData("AIM     ", "%s %+.1f deg", aimBar(turret.getErrorDeg()), turret.getErrorDeg());
        telemetry.addData("WOBBLE  ", "worst %.1f deg in last 2 s %s", worstErrDeg,
                worstErrDeg > 4 ? "<< shaky: less SPEED" : "");
        telemetry.addLine();
        telemetry.addLine("--- AIM OFFSET (D-pad LEFT/RIGHT nudge, UP save, DOWN delete) ---");
        telemetry.addData("Here    ", "table %+.1f + nudge %+.1f = %+.1f deg  (+ = left)",
                aim.getTableOffsetDeg(), trimDeg, aim.getTableOffsetDeg() + trimDeg);
        telemetry.addLine("  " + AimOffsetTable.describe());
        telemetry.addLine("  paste: AIM_OFFSET_TABLE = " + AimOffsetTable.asJava() + ";");
        telemetry.addLine();
        telemetry.addLine("--- TURRET (CIRCLE pick, TRIANGLE up, SQUARE down) ---");
        String[] vals = {String.format("%.2f", RobotConstants.Turret.KP_RATE),
                String.format("%.2f", RobotConstants.Turret.MAX_POWER),
                String.format("%.2f", Math.toDegrees(RobotConstants.Turret.TOLERANCE_RAD)),
                String.format("%.2f", Math.toDegrees(RobotConstants.Turret.RESUME_RAD))};
        for (int i = 0; i < NAMES.length; i++) {
            telemetry.addLine(String.format("%s %-14s %s", i == sel ? ">>" : "  ", NAMES[i], vals[i]));
        }
        telemetry.addLine(String.format("  paste: KP_RATE = %.2f; MAX_POWER = %.2f; TOL %.2f; RESUME %.2f deg",
                RobotConstants.Turret.KP_RATE, RobotConstants.Turret.MAX_POWER,
                Math.toDegrees(RobotConstants.Turret.TOLERANCE_RAD),
                Math.toDegrees(RobotConstants.Turret.RESUME_RAD)));
        telemetry.addLine();
        telemetry.addData("SHOT    ", s.valid ? String.format("%.0f rpm | wheel %.0f", s.flywheelRpm,
                shooter.getCurrentRpm()) : s.failReason);
        telemetry.addData("LEAD    ", "%s (L3) | intake %s (R1)", aim.isLeadEnabled() ? "ON" : "off",
                intakeOn ? "ON" : "off");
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
