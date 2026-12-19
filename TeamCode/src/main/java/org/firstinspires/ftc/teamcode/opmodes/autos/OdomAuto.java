package org.firstinspires.ftc.teamcode.opmodes.autos;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.OdomAim;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.pedro.PedroConstants;
import org.firstinspires.ftc.teamcode.subsystems.BallSorter;
import org.firstinspires.ftc.teamcode.subsystems.Feeder;
import org.firstinspires.ftc.teamcode.subsystems.PedroOdometry;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.BallType;
import org.firstinspires.ftc.teamcode.util.StartCheck;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

/**
 * NO-CAMERA AUTO. Fire the 4 pre-loads at a stored CELL coordinate, clear the HIVE, park.
 *
 * <h2>What this is, and what it deliberately is not</h2>
 * This is the camera-less fallback for {@code TIP AUTO}. It aims with {@link OdomAim} -- odometry
 * and a stored CELL position, no AprilTags -- and it does <b>one volley and the park, nothing
 * else</b>.
 *
 * <p>That is a choice, not a shortcut. The collection trips in {@code TIP AUTO} are worth having
 * because vision re-measures the CELL after every drive, so an 8-inch odometry error on the way
 * back is corrected before the next volley. Here nothing is corrected. Driving 45 inches out to a
 * pickup and back, with a dead-reckoned turret slewing 200 degrees in between and no sighting to
 * fix either, would put eight balls somewhere that is not the CELL. Shooting four from a measured
 * standstill is the honest ceiling without a camera.
 *
 * <p><b>Scoring:</b> this targets TIP 1 (20) + LEAVE (3) + PARK (5) = 28, which is the whole
 * per-robot AUTO ceiling anyway. The extra balls in {@code TIP AUTO} exist to earn the SECOND tip,
 * and a second tip needs eight balls in a CELL you cannot see.
 *
 * <h2>TEACH THE CELL FIRST -- this does not work without it</h2>
 * {@link OdomAim#cellX}/{@code cellY} is a static, so the teach-in carries over from
 * {@code NO-CAMERA TeleOp}:
 * <ol>
 *   <li>Run <b>NO-CAMERA TeleOp</b>, push the robot nose-on to the HIVE, press <b>GP1 BACK</b>.</li>
 *   <li>Stop that OpMode and select this one. The INIT screen must say <b>CELL TAUGHT</b>.</li>
 * </ol>
 * If it says <b>NOT TAUGHT</b> it is using {@code Hive.NOMINAL_FIELD_X/Y}, which that constant's own
 * javadoc admits was copied from a comment and never measured. It will miss. The INIT screen says so
 * rather than letting you find out during the match.
 *
 * <p>Teaching also survives a Restart Robot only if the app stays up -- it is a static field, not a
 * file. Re-teach after any app restart, and the screen will tell you if you forgot.
 *
 * <h2>The turret is the weak link, not odometry</h2>
 * The Pinpoint is good for a 30-second routine. The turret is two continuous-rotation servos with
 * <b>no position sensor</b>, dead-reckoned from the rate it was commanded, and the only thing that
 * ever corrected it was a tag. So this routine keeps the turret's work to a minimum: it fires from
 * the start pose without driving first, and only then moves. Every degree the turret slews before
 * the shot is error it cannot detect.
 *
 * <p>Set {@link #AIM_TRIM_DEG} if you know which way it misses -- with no camera that constant is
 * the only correction there is. Note it is NOT the same number as the vision path's
 * {@code AIM_OFFSET_PER_ABS_YAW}; that one scales with a camera yaw that does not exist here.
 */
@Autonomous(name = "NO-CAMERA AUTO (odometry aim)", group = "Match",
        preselectTeleOp = "NO-CAMERA TeleOp (odometry aim)")
public class OdomAuto extends OpMode {

    protected static final PoseFactory POSES = PoseFactory.degrees();

    /**
     * Where the robot is placed. <b>This pose is currently an ILLEGAL start -- see the INIT screen.</b>
     *
     * <p>It is the same number {@code TipAutoRed} uses, and it is wrong for both of them. (9.41,
     * 107.23) with x = 9.41 sits inside the red LOADING ZONE -- tile A5 (EFSG 8.3), 11 in deep from
     * the wall (FAC 3.4) -- and <b>G304.E forbids starting in the LOADING ZONE</b>. It is almost
     * certainly a copy of {@code BasicCompAuto.park = (9.4118, 107.414, 0)}, the same point to
     * 0.2 in: somebody used the PARK spot as the START spot.
     *
     * <p>FIRST publishes no start coordinate for BIOBUZZ. G304 publishes a zone, and Figure 11-1 is
     * captioned "Examples of allowed ROBOT starting <i>locations</i>". So this has to be measured on
     * your own field: anywhere along the perimeter wall, <b>touching it</b>, whole robot inside
     * columns A-C for red, not in the LOADING ZONE, not touching a FLOWER.
     *
     * <p>{@link StartCheck} checks the three geometric conditions of G304 every INIT and names the
     * one being broken, so this cannot sit here unnoticed again.
     */
    public static final Pose START_RED = POSES.of(9.4147, 107.2321, 0);

    /** Strafe this far along field Y to clear the HIVE (G409) and cross the LEAVE line. */
    public static double CLEAR_OFFSET_Y_IN = 22.0;

    /**
     * Where to PARK: tile A5, the red LOADING ZONE. Mirrored to F2 for blue.
     *
     * <p>Separate from {@link #START_RED} on purpose. PARK scores for finishing "at least partially
     * in its ALLIANCE'S LOADING ZONE" (Manual 10.5.4), and <b>Team Update 14, 17 Dec 2026</b>
     * narrowed "the" to "its" -- so red must finish on A5 and blue on F2. Driving back to a legal
     * start pose against a wall in column C would score nothing.
     */
    public static final Pose PARK_RED = POSES.of(9.4147, 107.2321, 0);

    /**
     * Set true ONCE {@code START_RED} is a pose measured on your own field.
     *
     * <p>Until then the routine will not drive to any absolute coordinate, because the Pinpoint is a
     * relative sensor and {@code follower.setPose(startPose())} is the only thing tying the code's
     * frame to the field. A declared start pose that is not where the robot actually sits makes every
     * absolute target wrong by that error, in position and heading both.
     */
    public static boolean START_POSE_MEASURED = false;

    /** Fixed aim correction, degrees, + = left. The only correction available with no camera. */
    public static double AIM_TRIM_DEG = 0.0;

    /** Ceiling on the volley. Generous: the wheel and turret are settled from INIT. */
    public static double SHOOT_BUDGET_MS = 6000;

    /** Ceiling on each drive. */
    public static double DRIVE_BUDGET_MS = 4500;

    private Follower follower;
    private PedroOdometry odometry;
    private Turret turret;
    private Shooter shooter;
    private BallSorter ballSorter;
    private Feeder feeder;
    private OdomAim aim;

    private String step = "init";
    private long startNano;
    private boolean started;
    private boolean prevCircle, prevSquare;

    private boolean blue() { return RobotConstants.alliance == RobotConstants.Alliance.BLUE; }

    /**
     * Blue is the red pose rotated <b>180 degrees about the field centre</b>, not reflected.
     *
     * <p>EFSG 8.3/8.4: red LOADING ZONE on tile A5 and blue's on F2; red GARDEN on A1 and blue's on
     * F6. A 180 degree rotation maps A5 to F2 and A1 to F6 exactly; a reflection about y = 72 gives
     * A2 and A6, both still in column A -- which is RED's half, so the reflected pose was an
     * illegal blue start under G304.A aimed at the red HIVE.
     */
    private Pose startPose() {
        return blue()
                ? POSES.of(StartCheck.blueX(START_RED.x()), StartCheck.blueY(START_RED.y()),
                        StartCheck.blueHeadingDeg(Math.toDegrees(START_RED.heading())))
                : START_RED;
    }

    private double clearOffsetYIn() { return blue() ? -CLEAR_OFFSET_Y_IN : CLEAR_OFFSET_Y_IN; }

    /** Tile A5 for red, its 180-degree partner F2 for blue. */
    private Pose parkPose() {
        return blue()
                ? POSES.of(StartCheck.blueX(PARK_RED.x()), StartCheck.blueY(PARK_RED.y()),
                        StartCheck.blueHeadingDeg(Math.toDegrees(PARK_RED.heading())))
                : PARK_RED;
    }

    private Pose clearPose() {
        return POSES.of(startPose().x(), startPose().y() + clearOffsetYIn(),
                Math.toDegrees(startPose().heading()));
    }

    private double elapsedSec() { return started ? (System.nanoTime() - startNano) / 1e9 : 0; }

    private double remainingMs() { return 30000 - elapsedSec() * 1000.0; }

    private Command label(String n) { return instant(() -> step = n); }

    // ==============================================================================================

    @Override
    public void init() {
        Scheduler.reset();

        follower = PedroConstants.createFollower(hardwareMap);
        follower.setPose(startPose());
        follower.update();
        // PedroOdometry, NEVER Odometry: Odometry's constructor calls resetPosAndIMU() on the same
        // cached Pinpoint, which would zero the pose Pedro is about to follow paths against.
        odometry = new PedroOdometry(hardwareMap, follower);

        turret = new Turret(hardwareMap);
        shooter = new Shooter(hardwareMap);
        ballSorter = new BallSorter(hardwareMap);
        feeder = new Feeder(hardwareMap, shooter);
        aim = new OdomAim(odometry, turret, shooter);
        feeder.setAimGate(aim::isAimedForShot);

        // No HiveTracker, no VisionPortal, anywhere. A broken camera must not be able to take INIT
        // down, which is the entire reason this file exists.

        turret.zeroHere();     // no position sensor: this IS the turret's reference for the match
        turret.enable();

        aim.setAssumedBall(BallType.POLLEN);   // the pre-loads are POLLEN
        aim.setAimingEnabled(true);
        aim.setFlywheelEnabled(true);

        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
    }

    @Override
    public void init_loop() {
        boolean c = gamepad1.circle, s = gamepad1.square;
        if (c && !prevCircle) RobotConstants.alliance = RobotConstants.Alliance.RED;
        if (s && !prevSquare) RobotConstants.alliance = RobotConstants.Alliance.BLUE;
        if ((c && !prevCircle) || (s && !prevSquare)) {
            follower.setPose(startPose());    // the mirror moved: re-seat the pose
            follower.update();
        }
        prevCircle = c; prevSquare = s;

        odometry.update();
        ballSorter.update();
        aim.update();
        feeder.update();

        telemetry.addLine("NO-CAMERA AUTO -- " + RobotConstants.alliance);
        telemetry.addLine("Fires the 4 pre-loads, clears the HIVE, parks. No collection trips.");
        telemetry.addLine();
        telemetry.addLine("Confirm all four:");
        telemetry.addData(" 1 turret straight forward", turret.getStatusText());
        telemetry.addData(" 2 4 POLLEN pre-loaded", "contacting the robot");
        telemetry.addData(" 3 CELL", OdomAim.isTaught()
                ? String.format("%.1f, %.1f  TAUGHT   range %.1f in",
                        OdomAim.cellX, OdomAim.cellY, aim.getRangeIn())
                : String.format("%.1f, %.1f  *** NOT TAUGHT -- IT WILL MISS ***",
                        OdomAim.cellX, OdomAim.cellY));
        telemetry.addData(" 4 flywheel", shooter.getTargetRpm() > 0
                ? String.format("%.0f / %.0f rpm  %s", shooter.getCurrentRpm(),
                        shooter.getTargetRpm(), shooter.isAtSpeed() ? "READY" : "spinning up")
                : "not commanded");
        telemetry.addLine();
        telemetry.addLine();
        telemetry.addLine(StartCheck.statusText(startPose().x(), startPose().y(),
                RobotConstants.alliance));
        telemetry.addData("Alliance", "GP1 circle = RED, square = BLUE");
        telemetry.addData("Aim", aim.getReadinessText());
        telemetry.addData("Trim", "%+.1f deg (OdomAuto.AIM_TRIM_DEG)", AIM_TRIM_DEG);
        if (!OdomAim.isTaught()) {
            telemetry.addLine();
            telemetry.addLine("TEACH IT: run NO-CAMERA TeleOp, push the robot nose-on to");
            telemetry.addLine("the HIVE, press GP1 BACK, then come back here.");
        }
        telemetry.update();
    }

    // ==============================================================================================

    private Command routine() {
        return sequential(
                label("1 volley -- the 4 pre-loads"),
                race(
                        sequential(
                                feeder.resetCountCommand(),
                                waitUntil(aim::isReadyToFire),
                                instant(() -> feeder.startVolley(RobotConstants.Feed.VOLLEY_BALLS)),
                                waitUntil(() -> !feeder.isVolleyActive())),
                        waitMs(SHOOT_BUDGET_MS)),
                instant(feeder::cancelQueued),

                // G409: do not sit under the HIVE catching what the tipped CELL drops. Crosses the
                // LEAVE line on the way, so this one move earns 3 and sets up the 5.
                label("2 clear the HIVE and LEAVE"),
                driveTo(this::clearPose),

                // PARK is scored in the LOADING ZONE, which is NOT where a legal start pose is --
                // but driving to an ABSOLUTE coordinate only means anything once the start pose has
                // been measured. Until then come back to the start pose: a relative move.
                label("3 park"),
                driveTo(START_POSE_MEASURED ? this::parkPose : this::startPose),

                label("DONE"),
                instant(this::parkEverything));
    }

    /** Drive, timed out, from wherever the robot actually is. */
    private Command driveTo(java.util.function.Supplier<Pose> to) {
        // See TipAuto.driveTo: a timed-out race left the follower chasing the dead path while the
        // routine started the next one on top of it. hold() cancels the path and pins the robot.
        return sequential(driveLeg(to), instant(() -> follower.hold(follower.pose())));
    }

    private Command driveLeg(java.util.function.Supplier<Pose> to) {
        return lazy(() -> race(
                sequential(
                        // linear(from, to): heading starts at `from`, ends at `to` (pedro-core
                        // 3.0.1 bytecode). The old linear(to, from) ended every turning leg facing
                        // where it started.
                        follow(follower, line(follower.pose(), to.get())
                                .linear(follower.pose(), to.get())).requiring(follower),
                        // follow() finishes at parametric end, with the robot still moving.
                        // isBusy() is the strict test.
                        waitUntil(() -> !follower.isBusy())),
                waitMs(Math.max(250, Math.min(DRIVE_BUDGET_MS, remainingMs() - 250)))));
    }

    private void parkEverything() {
        feeder.stopTransfer();
        feeder.cancelQueued();
        feeder.manualIntake(0);
        aim.setAimingEnabled(false);
        shooter.idle();
        turret.stop();
    }

    @Override
    public void start() {
        // RE-ASSERT THE POSE AT PLAY. THIS IS THE BUG THAT DROVE THE ROBOT INTO THE HIVE.
        //
        // PedroConstants sets PinpointLocalizer.ResetMode.RECALIBRATE_IMU, so constructing the
        // follower calls GoBildaPinpointDriver.recalibrateIMU(). That takes about 250 ms and it
        // RE-ZEROES THE HEADING REFERENCE at whatever orientation the robot is physically in.
        // init() then calls setPose(startPose()), which does push x, y AND heading into the sensor
        // (verified in PinpointLocalizer.setPose bytecode) -- but the recalibration finishes AFTER
        // that and clobbers the heading back to 0.
        //
        // With the old start pose that was invisible: its heading WAS 0, so being reset to 0 cost
        // nothing. The moment the start heading became 90 (robot against the audience wall facing
        // into the field) the clobber became a 90 degree frame error, and every field-frame move
        // came out rotated. Commanding "48 in toward the red wall" executed as "48 in up the field"
        // -- straight into the HIVE.
        //
        // Setting it again here, at PLAY, is immune: the recalibration finished during INIT, which
        // is never shorter than a quarter second.
        follower.setPose(startPose());
        follower.update();

        startNano = System.nanoTime();
        started = true;
        // The fixed trim is applied once, here, rather than every loop: nudgeAimTrimDeg accumulates.
        aim.clearTrims();
        aim.nudgeAimTrimDeg(AIM_TRIM_DEG);
        schedule(routine());
    }

    @Override
    public void loop() {
        odometry.update();
        follower.update();
        ballSorter.update();
        aim.update();
        feeder.update();
        Scheduler.execute();

        telemetry.addData("Step", step);
        telemetry.addData("Clock", "%.1f s   %.1f s left", elapsedSec(), remainingMs() / 1000.0);
        telemetry.addData("Aim", aim.getReadinessText());
        telemetry.addData("CELL", "%.1f, %.1f %s   range %.1f in", OdomAim.cellX, OdomAim.cellY,
                OdomAim.isTaught() ? "taught" : "NOT TAUGHT", aim.getRangeIn());
        telemetry.addData("Turret", turret.getStatusText());
        telemetry.addData("Flywheel", "%.0f / %.0f rpm",
                shooter.getCurrentRpm(), shooter.getTargetRpm());
        telemetry.addData("Shots", "%d   %s", feeder.getShotsFired(), feeder.getLastBurstEnd());
        telemetry.addData("Pose", "%.1f, %.1f @ %.0f deg",
                follower.pose().x(), follower.pose().y(),
                Math.toDegrees(follower.pose().heading()));
        String fault = shooter.getFaultText();
        if (fault != null) telemetry.addLine("!! " + fault);
        telemetry.update();
    }

    @Override
    public void stop() {
        parkEverything();
    }
}
