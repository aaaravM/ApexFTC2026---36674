package org.firstinspires.ftc.teamcode.opmodes.autos;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.AimController;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.pedro.PedroConstants;
import org.firstinspires.ftc.teamcode.subsystems.BallSorter;
import org.firstinspires.ftc.teamcode.subsystems.Feeder;
import org.firstinspires.ftc.teamcode.subsystems.PedroOdometry;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.BallType;
import org.firstinspires.ftc.teamcode.vision.HiveTracker;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

/**
 * The competition autonomous: <b>tip the HIVE, leave, park</b>. 30 seconds, one button.
 *
 * <h2>Why this is so much shorter than the auto it replaces</h2>
 * {@code BasicCompAuto} drives a nine-path circuit collecting and shooting balls. Against the
 * actual scoring table that earns <b>nothing</b> beyond what sitting still and parking earns, and
 * it cannot fit in 30 seconds anyway. The Competition Manual's AUTO column has exactly three
 * entries:
 *
 * <table>
 *   <tr><th>Action</th><th>AUTO points</th></tr>
 *   <tr><td>HIVE TIP</td><td><b>20</b></td></tr>
 *   <tr><td>PARK</td><td>5</td></tr>
 *   <tr><td>LEAVE</td><td>3</td></tr>
 * </table>
 *
 * <p>Balls themselves are worth <b>zero in AUTO</b>. Elements in a CELL score 2 each, but only in
 * the TELEOP column, assessed once at the end of the match -- and they get dumped on the floor by
 * the next tip regardless. So the per-robot AUTO ceiling is 28 points, and 8 of those are nearly
 * free.
 *
 * <h2>The part that makes 20 points cheap</h2>
 * Three facts line up:
 * <ol>
 *   <li>Field setup stages <b>3 NECTAR in each upward-facing CELL</b> (Manual 10.3.1).</li>
 *   <li>Each robot starts <b>contacting exactly 4 pre-loaded POLLEN</b> (G304.G).</li>
 *   <li>Each HIVE is calibrated to tip at <b>3 POLLEN + 3 NECTAR</b>, or 8 POLLEN alone
 *       (Event Field Setup Guide section 12, "Hive Calibration").</li>
 * </ol>
 *
 * <p>So the 3 NECTAR are already in the CELL, and <b>three of our four pre-loads finish the job</b>.
 * No driving to collect anything, no second trip. Shoot three, keep one spare for a miss.
 *
 * <p>Do not try for a second tip. Tipping rotates the CELL away and the one that comes up is
 * <b>empty</b> -- all 16 NECTAR are accounted for at setup, 6 in the upward CELLs and 10 in the
 * ALLIANCE AREAS -- so the next tip needs the full 8 POLLEN. That is not a 30-second job.
 *
 * <h2>Two rules this routine exists to obey</h2>
 * <ul>
 *   <li><b>G409</b>: a robot may not catch or deflect an element released by a tipping HIVE until
 *       it has contacted something else. Balls rain out of the CELL that rotates down, so the
 *       robot drives out of the HIVE footprint instead of sitting under it. That move earns LEAVE
 *       on the way.</li>
 *   <li><b>Manual 10.5.1</b> warns that launching at the downward-facing CELL while the HIVE is
 *       still tipping can disrupt the motion and void the tip. Hence {@link #TIP_SETTLE_MS} between
 *       the third shot and anything else.</li>
 * </ul>
 *
 * <h2>Time, and where it goes</h2>
 * The turret pre-aims during <b>init</b>, and the flywheel spins up there too <b>provided the HIVE
 * is already in view</b> -- the RPM comes from a ballistic solution, which needs a range, which
 * needs a sighting. When it is in view that is two or three seconds of the thirty for free, since
 * init is unlimited and the match clock has not started. When it is not, nothing fires at all, and
 * the init checklist says so in those words rather than implying a blind shot is possible.
 *
 * <p>Every phase is wrapped in a {@code race} against a timer. {@code follow()} completes at
 * parametric end rather than when the robot has settled, and nothing in Pedro times out a path
 * that never finishes, so without these a single wedged path silently eats the rest of autonomous
 * and the park with it. On total vision failure the shoot phase expires and the robot still banks
 * LEAVE and PARK.
 */
public abstract class TipAuto extends OpMode {

    // ==============================================================================================
    // Per-alliance geometry. Override in the Red/Blue subclasses.
    // ==============================================================================================

    /** Where the robot is placed, and where it shoots from without moving. */
    protected abstract Pose startPose();

    protected abstract RobotConstants.Alliance alliance();

    /**
     * How far to strafe, in field inches along Y, to clear the HIVE footprint and cross the LEAVE
     * line. Positive is field +Y. Sign flips between alliances.
     */
    protected abstract double clearOffsetYIn();

    /**
     * Clear of the HIVE footprint and across the LEAVE line.
     *
     * <p>DERIVED from {@link #startPose()} rather than written as its own field coordinate, and
     * that is deliberate: the start pose is measured, so anything expressed relative to it
     * inherits that measurement instead of adding a second guess. An earlier version had absolute
     * coordinates here that nobody had driven, which is exactly the kind of number that looks
     * authoritative and puts the robot in a wall.
     *
     * <p>Only Y changes, so X stays at whatever clearance from the wall the start pose already
     * has. An 18 in robot's centre must stay 9 in from any wall, and a pure Y move cannot violate
     * that if the start pose does not.
     *
     * <p>Override it if you measure something better off the Pedro visualiser.
     */
    protected Pose clearPose() {
        return POSES.of(startPose().x(), startPose().y() + clearOffsetYIn(),
                Math.toDegrees(startPose().heading()));
    }

    /**
     * Final parking spot. Defaults to driving back to the start pose, which for both alliances is
     * inside the parking zone the robot was placed in. Override if you want to park elsewhere.
     */
    protected Pose parkPose() {
        return startPose();
    }

    protected static final PoseFactory POSES = PoseFactory.degrees();

    // ==============================================================================================
    // Budget. Tunable, but the sum must stay under 30 s with margin.
    // ==============================================================================================

    /** POLLEN to fire at the CELL. 3 tips it; the 4th is the spare. */
    public static int SHOTS_FOR_TIP = 3;

    /** Fire the spare after the tip has settled, if the clock allows. */
    public static boolean FIRE_SPARE = true;

    /** Hard ceiling on the shoot phase. Expires -> skip to leaving and parking. */
    public static double SHOOT_BUDGET_MS = 11000;

    /** Let the HIVE finish tipping before doing anything else near it. */
    public static double TIP_SETTLE_MS = 700;

    /** Hard ceiling on each drive. */
    public static double DRIVE_BUDGET_MS = 6500;

    /** Stop firing the spare if less than this remains. */
    public static double RESERVE_FOR_PARK_MS = 9000;

    // ==============================================================================================

    private Follower follower;
    private PedroOdometry odometry;
    private HiveTracker hiveTracker;
    private Turret turret;
    private Shooter shooter;
    private BallSorter ballSorter;
    private Feeder feeder;
    private AimController aim;

    private String step = "init";
    private long startNano;
    private boolean started;

    private double elapsedSec() {
        return started ? (System.nanoTime() - startNano) / 1e9 : 0;
    }

    private double remainingMs() {
        return 30000 - elapsedSec() * 1000.0;
    }

    private Command label(String name) { return instant(() -> step = name); }

    // ==============================================================================================
    // Init
    // ==============================================================================================

    @Override
    public void init() {
        Scheduler.reset();
        RobotConstants.alliance = alliance();

        follower = PedroConstants.createFollower(hardwareMap);
        follower.setPose(startPose());
        follower.update();

        // PedroOdometry, NEVER Odometry. Both resolve to the same cached Pinpoint object, and
        // Odometry's constructor calls resetPosAndIMU() on it -- which would zero the pose Pedro
        // is following to, from inside a routine that is about to follow paths. Nothing errors;
        // the robot just drives to the wrong places.
        odometry = new PedroOdometry(hardwareMap, follower);

        hiveTracker = new HiveTracker(hardwareMap);
        turret = new Turret(hardwareMap);
        shooter = new Shooter(hardwareMap);
        ballSorter = new BallSorter(hardwareMap);
        feeder = new Feeder(hardwareMap, shooter);   // shooter: ends each burst on the RPM dip
        aim = new AimController(odometry, hiveTracker, turret, shooter, ballSorter);

        // The turret starts wherever it was left. On the CR-servo path there is no sensor to say
        // otherwise, so this declaration IS the turret's reference for the whole match: place it
        // pointing straight forward before pressing INIT.
        turret.zeroHere();
        turret.enable();

        hiveTracker.setManualExposure();

        // Pre-aim open loop at where the HIVE is before anyone has tipped it, so the turret is
        // roughly there before vision has to find it. Vision takes over the moment it sees a
        // cluster; this only saves the slew.
        double dx = RobotConstants.Hive.NOMINAL_FIELD_X - startPose().x();
        double dy = RobotConstants.Hive.NOMINAL_FIELD_Y - startPose().y();
        turret.setTargetFieldAngleRad(Math.atan2(dy, dx), startPose().heading());

        // Centre the search sweep on that pre-aim, so if the HIVE is not in frame at START the
        // turret hunts around where it should be instead of around turret zero. This is what makes
        // an approximate NOMINAL_FIELD_X/Y good enough: it only has to get the search started.
        aim.setSearchCentreRad(Math.toRadians(turret.getTargetAngleDeg()));

        // We fire POLLEN in auto: the pre-loads are POLLEN and the colour sensor cannot see into
        // the hopper before anything has moved. Saying so lets the flywheel spin to the right
        // speed during init instead of waiting for a reading after START.
        aim.setAssumedBall(BallType.POLLEN);
        aim.setAimingEnabled(true);

        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
    }

    /**
     * Spin up and acquire while the match clock is still stopped.
     *
     * <p>init_loop runs for as long as the field crew takes, so everything that can be ready before
     * START should be ready before START. A flywheel spin-up is two to three seconds of a
     * thirty-second period.
     */
    @Override
    public void init_loop() {
        follower.update();
        odometry.update();
        ballSorter.update();
        hiveTracker.update(odometry, turret.getAngleRad(), turret.getRateRadPerSec());
        aim.update();
        feeder.update();

        telemetry.addLine("TIP AUTO -- " + alliance());
        telemetry.addLine();
        telemetry.addLine("Before START, confirm all four:");
        telemetry.addData(" 1 turret straight forward", turret.getStatusText());
        telemetry.addData(" 2 4 POLLEN pre-loaded", "contacting the robot");
        // THIS LINE USED TO SAY "will shoot blind on the pre-aim". It will not, and saying so
        // invited the crew to press START on a broken camera and score 8 instead of 28 with four
        // POLLEN still aboard. Without a sighting there is no range, so Ballistics has no
        // solution, so no RPM is ever commanded and the fire gate never opens. The pre-aim only
        // points the turret; it is not an aim point and cannot become one until
        // Hive.NOMINAL_FIELD_X/Y are actually measured rather than copied from a comment.
        telemetry.addData(" 3 HIVE seen", hiveTracker.hasTarget()
                ? String.format("YES  %s  %.0f in", hiveTracker.getLastClusterName(),
                        hiveTracker.getLastRange())
                : aim.isSearching()
                        ? "searching... turret is sweeping to find it"
                        : "NO -- nothing fires until it is seen. Check the camera.");
        telemetry.addData(" 4 flywheel", shooter.getTargetRpm() > 0
                ? String.format("%.0f / %.0f rpm  %s", shooter.getCurrentRpm(),
                        shooter.getTargetRpm(), shooter.isAtSpeed() ? "READY" : "spinning up")
                : "not commanded -- no target, so no solution");
        telemetry.addLine();
        telemetry.addData("Aim", aim.getReadinessText());
        String fault = shooter.getFaultText();
        if (fault != null) telemetry.addLine("!! " + fault);
        telemetry.update();
    }

    // ==============================================================================================
    // The routine
    // ==============================================================================================

    private Command routine() {
        return sequential(
                label("1 shoot for the tip"),
                // race: whichever finishes first ends the phase. The shot count normally wins; the
                // timer wins if vision never acquires or the flywheel never settles, and then the
                // robot still gets out and parks instead of standing still for 30 seconds.
                race(
                        sequential(
                                feeder.resetCountCommand(),
                                feeder.runTransferCommand(),
                                fireGated(SHOTS_FOR_TIP),
                                feeder.waitForIdle()),
                        waitMs(SHOOT_BUDGET_MS)),

                label("2 let the HIVE settle"),
                instant(feeder::stopTransfer),
                waitMs(TIP_SETTLE_MS),

                label("3 spare shot"),
                // Fired only if the clock allows, because we cannot observe whether the tip
                // actually happened. A retry is worth about half of 20 points on a miss; being
                // late to park costs 5 with certainty.
                race(
                        sequential(
                                instant(() -> {
                                    if (FIRE_SPARE && remainingMs() > RESERVE_FOR_PARK_MS) {
                                        feeder.runTransfer();
                                        feeder.requestShot();
                                    }
                                }),
                                feeder.waitForIdle()),
                        waitMs(2500)),
                instant(feeder::stopTransfer),

                label("4 clear the HIVE and LEAVE"),
                // G409: do not be under the HIVE catching what it just dumped. This also crosses
                // the LEAVE line, so the move earns 3 points on its way to earning 5.
                drive(startPose(), clearPose()),

                label("5 park"),
                drive(clearPose(), parkPose()),

                label("DONE"),
                instant(this::parkEverything));
    }

    /**
     * Queue {@code n} shots, each released only when the whole aim stack agrees.
     *
     * <p>The gate is the point. {@link AimController#isReadyToFire()} requires a valid ballistic
     * solution, a settled turret, a flywheel that has been at speed <i>continuously</i>, and a
     * target estimate fresh enough to believe. A ball fed before all four hold is a ball that does
     * not count toward the tip -- and the tip is the whole auto.
     */
    private Command fireGated(int n) {
        return sequential(
                waitUntil(aim::isReadyToFire),
                instant(() -> feeder.requestShot()),
                // Wait for the kicker to cycle AND for the gate to close and reopen, so the next
                // ball waits for the flywheel to recover rather than chasing the first one out.
                feeder.waitForIdle(),
                n > 1 ? fireGated(n - 1) : instant(() -> { }));
    }

    /** One path, with a timeout and a real settle test. */
    private Command drive(Pose from, Pose to) {
        return race(
                sequential(
                        follow(follower, straight(from, to)).requiring(follower),
                        // follow() completes at parametric end, which fires while the robot is
                        // still moving and still correcting heading. isBusy() is the strict test:
                        // Pedro clears it only once heading, translation and velocity have all
                        // settled. Without this the next step starts mid-drift.
                        waitUntil(() -> !follower.isBusy())),
                waitMs(DRIVE_BUDGET_MS));
    }

    /**
     * A straight path between two poses.
     *
     * <p>The swapped {@code linear()} arguments are deliberate. Pedro 3's {@code line()} applies a
     * heading interpolation in the opposite order to {@code curve()}; the team README records it,
     * and {@code BasicCompAuto} applies the same workaround throughout. Passing them in the
     * obvious order makes the robot unwind its heading the wrong way around.
     */
    private Path straight(Pose from, Pose to) {
        return line(from, to).linear(to, from);
    }

    private void parkEverything() {
        feeder.stopTransfer();
        feeder.cancelQueued();
        aim.setAimingEnabled(false);
        shooter.idle();
        turret.stop();
    }

    // ==============================================================================================
    // Loop
    // ==============================================================================================

    @Override
    public void start() {
        startNano = System.nanoTime();
        started = true;
        schedule(routine());
    }

    @Override
    public void loop() {
        // Fixed order, once each. Odometry first because everything below reads a pose; vision
        // before aim because aim consumes the target estimate; feeder last so a shot requested
        // this loop is acted on next loop rather than inside the same one.
        follower.update();
        odometry.update();
        ballSorter.update();
        hiveTracker.update(odometry, turret.getAngleRad(), turret.getRateRadPerSec());
        aim.update();
        feeder.update();
        Scheduler.execute();

        telemetry.addData("Step", step);
        telemetry.addData("Clock", "%.1f s   %.1f s left", elapsedSec(), remainingMs() / 1000.0);
        telemetry.addData("Shots", "%d of %d", feeder.getShotsFired(), SHOTS_FOR_TIP);
        telemetry.addLine();
        telemetry.addData("Aim", aim.getReadinessText());
        telemetry.addData("Turret", turret.getStatusText());
        telemetry.addData("Flywheel", "%.0f / %.0f rpm",
                shooter.getCurrentRpm(), shooter.getTargetRpm());
        telemetry.addData("Target", hiveTracker.hasTarget()
                ? String.format("%.0f in  age %.2f s", hiveTracker.getLastRange(),
                        hiveTracker.getEstimateAgeSec())
                : "none");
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
        if (hiveTracker != null) hiveTracker.close();
    }
}
