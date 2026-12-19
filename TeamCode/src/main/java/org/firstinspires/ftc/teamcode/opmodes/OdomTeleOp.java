package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.OdomAim;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.BallSorter;
import org.firstinspires.ftc.teamcode.subsystems.Feeder;
import org.firstinspires.ftc.teamcode.subsystems.Flower;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.Odometry;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.BallType;

import java.util.List;

/**
 * NO-CAMERA TELEOP. Aims from odometry alone, for when the camera is broken.
 *
 * <h2>Read this first</h2>
 * This does <b>not</b> replace APEX TeleOp and it is not as good. The camera corrects two things
 * that odometry cannot, and with it gone you are the correction:
 * <ul>
 *   <li>The turret has <b>no position sensor</b>. Its angle is dead-reckoned from the rate it was
 *       commanded and was only ever corrected by a tag sighting. It will drift, and it drifts more
 *       the more it slews. This is the big one.</li>
 *   <li>The CELL is a stored coordinate, not a measurement. If it is wrong, every shot is wrong the
 *       same way, and a HIVE tip moves it with nothing watching.</li>
 * </ul>
 *
 * <p>So the trim buttons are not a nicety here, they are the control loop. Expect to re-trim during
 * a match, and press <b>GP1 BACK</b> to re-teach the CELL whenever you get a chance.
 *
 * <h2>Set the CELL up before you drive (this is the whole calibration)</h2>
 * <ol>
 *   <li>Push the robot square up to the HIVE until it is touching, nose on.</li>
 *   <li>Press <b>GP1 BACK</b>. The screen changes to {@code CELL  TAUGHT}.</li>
 *   <li>Drive away. The aim now works from odometry.</li>
 * </ol>
 * One measurement of your own robot sets {@link OdomAim#markAheadIn} -- centre of the robot to the
 * CELL opening, with the robot touching. It ships at 18 in; <b>measure yours</b>. Everything else is
 * odometry's job.
 *
 * <p>The taught CELL is a static, so the no-camera auto picks up the same number without you
 * teaching it twice. If the screen says {@code CELL  nominal (NOT taught)} then it is using
 * {@code Hive.NOMINAL_FIELD_X/Y}, whose own javadoc admits it was copied from a comment and never
 * measured -- treat that as "will miss" rather than "probably fine".
 *
 * <h2>Controls -- two drivers, same as APEX where it can be</h2>
 * <b>GAMEPAD 1 -- driving</b>
 * <table>
 *   <tr><td>Sticks</td><td>drive (field centric), left stick translate, right stick turn</td></tr>
 *   <tr><td>L1 / R1</td><td>slow / fast</td></tr>
 *   <tr><td>BACK</td><td><b>teach the CELL</b> -- robot touching the HIVE, nose on</td></tr>
 *   <tr><td>START</td><td>forget the CELL, back to the nominal guess</td></tr>
 *   <tr><td>TOUCHPAD</td><td>re-zero the field heading (robot facing downfield)</td></tr>
 * </table>
 *
 * <b>GAMEPAD 2 -- shooting</b>
 * <table>
 *   <tr><td>R2</td><td>fire one</td></tr>
 *   <tr><td>L2 + R2</td><td>fire a 4-ball volley</td></tr>
 *   <tr><td>R1</td><td>intake</td></tr>
 *   <tr><td>L1</td><td>reverse the intake (clear a jam)</td></tr>
 *   <tr><td>Right stick X</td><td>turret by hand -- overrides the aim while held</td></tr>
 *   <tr><td>D-pad left / right</td><td><b>aim trim</b> -/+ 0.5 deg (+ = left)</td></tr>
 *   <tr><td>D-pad up / down</td><td><b>RPM trim</b> +/- 25</td></tr>
 *   <tr><td>CROSS</td><td>clear both trims</td></tr>
 *   <tr><td>TOUCHPAD</td><td>shooter off / on (the turret keeps aiming)</td></tr>
 *   <tr><td>CIRCLE / SQUARE</td><td>ball type: POLLEN / NECTAR</td></tr>
 * </table>
 *
 * <p>The right-stick dead zone is <b>0.35</b>, matching APEX. It is that high for a reason recorded
 * there: at 0.15 a resting stick silently took the turret off auto-aim, because driving it by hand
 * skips the control loop entirely.
 */
@TeleOp(name = "NO-CAMERA TeleOp (odometry aim)", group = "Comp")
public class OdomTeleOp extends OpMode {

    /** Right-stick deflection before the gunner is judged to be steering the turret. */
    private static final double MANUAL_TURRET_DEAD_ZONE = 0.35;
    private static final double MANUAL_TURRET_POWER = 0.45;

    private static final double AIM_TRIM_STEP_DEG = 0.5;
    private static final double RPM_TRIM_STEP = 25;

    private MecanumDrive drive;
    private Odometry odometry;
    private Turret turret;
    private Shooter shooter;
    private BallSorter ballSorter;
    private Feeder feeder;
    private Flower flower;
    private OdomAim aim;
    private List<LynxModule> hubs;

    private boolean prevBack, prevStart, prevTouch1, prevTouch2;
    private boolean prevLeft, prevRight, prevUp, prevDown, prevCross;

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        drive = new MecanumDrive(hardwareMap);
        // Odometry (not PedroOdometry): no follower here, and its constructor zeroing the Pinpoint
        // is exactly what a TeleOp wants -- the robot is placed by hand before INIT.
        odometry = new Odometry(hardwareMap);
        turret = new Turret(hardwareMap);
        shooter = new Shooter(hardwareMap);
        ballSorter = new BallSorter(hardwareMap);
        feeder = new Feeder(hardwareMap, shooter);
        flower = new Flower(hardwareMap);
        aim = new OdomAim(odometry, turret, shooter);
        feeder.setAimGate(aim::isAimedForShot);

        // NO HiveTracker and NO VisionPortal is constructed anywhere in this OpMode. That is the
        // point: a broken camera throws or hangs at INIT, and this has to come up without one.

        turret.zeroHere();      // no position sensor: this declaration IS the turret's reference
        turret.enable();
        aim.setAimingEnabled(true);
        aim.setAssumedBall(BallType.POLLEN);

        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
    }

    @Override
    public void init_loop() {
        // Alliance, same keys as every other OpMode here.
        if (gamepad1.circle) RobotConstants.alliance = RobotConstants.Alliance.RED;
        if (gamepad1.square) RobotConstants.alliance = RobotConstants.Alliance.BLUE;

        telemetry.addLine("NO-CAMERA TELEOP -- aims from odometry only");
        telemetry.addLine();
        telemetry.addData("Alliance", "%s   (GP1 circle = RED, square = BLUE)",
                RobotConstants.alliance);
        telemetry.addData("Turret", "point it STRAIGHT FORWARD before PLAY -- %s",
                turret.getStatusText());
        telemetry.addLine();
        telemetry.addLine("After PLAY: push the robot nose-on to the HIVE and press GP1 BACK");
        telemetry.addLine("to teach the CELL. Until then it uses an unmeasured guess.");
        telemetry.addData("CELL now", OdomAim.isTaught()
                ? String.format("%.1f, %.1f  TAUGHT", OdomAim.cellX, OdomAim.cellY)
                : String.format("%.1f, %.1f  nominal (NOT taught)", OdomAim.cellX, OdomAim.cellY));
        telemetry.update();
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();

        odometry.update();
        ballSorter.update();

        driveBase();
        cellTeachIn();
        gunner();

        aim.update();
        feeder.update();

        show();
    }

    // ==============================================================================================

    private void driveBase() {
        double speed = gamepad1.left_bumper ? 0.35 : gamepad1.right_bumper ? 1.0 : 0.7;
        drive.driveFieldCentric(
                MecanumDrive.shapeStick(-gamepad1.left_stick_y) * speed,
                MecanumDrive.shapeStick(gamepad1.left_stick_x) * speed,
                MecanumDrive.shapeStick(gamepad1.right_stick_x) * speed,
                odometry.getHeadingRad());

        boolean t = gamepad1.touchpad;
        if (t && !prevTouch1) odometry.resetPoseAndCalibrateImu();
        prevTouch1 = t;
    }

    private void cellTeachIn() {
        boolean back = gamepad1.back;
        if (back && !prevBack) OdomAim.markCellAhead(odometry);
        prevBack = back;

        boolean start = gamepad1.start;
        if (start && !prevStart) OdomAim.forgetCell();
        prevStart = start;
    }

    private void gunner() {
        // ---- turret by hand ------------------------------------------------------------------
        double stick = gamepad2.right_stick_x;
        aim.setManualTurretPower(Math.abs(stick) > MANUAL_TURRET_DEAD_ZONE
                ? Math.signum(stick) * MANUAL_TURRET_POWER : 0);

        // ---- trims: the only feedback loop left with no camera ---------------------------------
        boolean l = gamepad2.dpad_left, r = gamepad2.dpad_right;
        boolean u = gamepad2.dpad_up, d = gamepad2.dpad_down;
        if (l && !prevLeft)  aim.nudgeAimTrimDeg(-AIM_TRIM_STEP_DEG);
        if (r && !prevRight) aim.nudgeAimTrimDeg(+AIM_TRIM_STEP_DEG);
        if (u && !prevUp)    aim.nudgeRpmTrim(+RPM_TRIM_STEP);
        if (d && !prevDown)  aim.nudgeRpmTrim(-RPM_TRIM_STEP);
        prevLeft = l; prevRight = r; prevUp = u; prevDown = d;

        boolean x = gamepad2.cross;
        if (x && !prevCross) aim.clearTrims();
        prevCross = x;

        // ---- shooter on/off --------------------------------------------------------------------
        boolean t2 = gamepad2.touchpad;
        if (t2 && !prevTouch2) aim.setFlywheelEnabled(!aim.isFlywheelEnabled());
        prevTouch2 = t2;

        if (gamepad2.circle) aim.setAssumedBall(BallType.POLLEN);
        // There is no bare NECTAR: the enum splits it by colour because the two have different
        // drag, so the ballistics needs to know which. Take it from the alliance set at INIT.
        if (gamepad2.square) {
            aim.setAssumedBall(RobotConstants.alliance == RobotConstants.Alliance.RED
                    ? BallType.NECTAR_RED : BallType.NECTAR_BLUE);
        }

        // ---- intake --------------------------------------------------------------------------
        if (gamepad2.left_bumper)       feeder.manualIntake(-RobotConstants.Feed.TRANSFER_POWER);
        else if (gamepad2.right_bumper) feeder.manualIntake(RobotConstants.Feed.TRANSFER_POWER);
        else                            feeder.manualIntake(0);

        // ---- firing ----------------------------------------------------------------------------
        boolean fire = gamepad2.right_trigger > 0.5;
        boolean volley = gamepad2.left_trigger > 0.5;
        if (fire && !prevFire) {
            if (volley) feeder.startVolley(RobotConstants.Feed.VOLLEY_BALLS);
            else        feeder.requestShot();
        }
        prevFire = fire;
    }

    private boolean prevFire;

    private void show() {
        telemetry.addData("AIM ", aim.getReadinessText());
        telemetry.addData("CELL", OdomAim.isTaught()
                ? String.format("%.1f, %.1f  TAUGHT", OdomAim.cellX, OdomAim.cellY)
                : String.format("%.1f, %.1f  NOT TAUGHT -- press GP1 BACK at the HIVE",
                        OdomAim.cellX, OdomAim.cellY));
        telemetry.addData("Range", "%.1f in", aim.getRangeIn());
        telemetry.addLine();
        telemetry.addData("TRIM", "aim %+.1f deg   rpm %+.0f   (GP2 dpad; cross clears)",
                aim.getAimTrimDeg(), aim.getRpmTrim());
        telemetry.addData("Wheel", "%.0f / %.0f rpm %s", shooter.getCurrentRpm(),
                shooter.getTargetRpm(), shooter.isAtSpeed() ? "READY" : "");
        telemetry.addData("Turret", turret.getStatusText());
        telemetry.addLine();
        telemetry.addData("Pose", "%.1f, %.1f @ %.0f deg",
                odometry.getX(), odometry.getY(), odometry.getHeadingDeg());
        telemetry.addData("Ball", aim.getAssumedBall());
        telemetry.addData("Feed", feeder.getStatusText());
        telemetry.addData("Flower", flower.status());
        String fault = shooter.getFaultText();
        if (fault != null) telemetry.addLine("!! " + fault);
        telemetry.addLine();
        telemetry.addLine("NO CAMERA: the aim is dead-reckoned. It drifts. Re-teach and re-trim.");
        telemetry.update();
    }

    @Override
    public void stop() {
        drive.stop();
        feeder.stopTransfer();
        feeder.cancelQueued();
        feeder.manualIntake(0);
        shooter.idle();
        turret.stop();
    }
}
