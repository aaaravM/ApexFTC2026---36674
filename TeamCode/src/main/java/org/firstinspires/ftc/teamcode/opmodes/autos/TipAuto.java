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
import org.firstinspires.ftc.teamcode.subsystems.Intake;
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
 * No driving to collect anything, no second trip. All four are fired in one fast volley.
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
 *       still tipping can disrupt the motion and void the tip. The team chose (2026-12-07) to fire
 *       all 4 in one ~1 s volley anyway, because single-ball shots are not clean on this robot;
 *       the 4th ball arriving as the HIVE starts to tip is the accepted risk.</li>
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
     * Field Y of THIS alliance's HIVE, inches. Used only to point the turret roughly the right way
     * during init and to centre the search sweep, so a few inches out costs a little slew.
     * Defaults to the RED value; blue overrides it.
     */
    protected double hiveNominalY() { return RobotConstants.Hive.NOMINAL_FIELD_Y; }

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

    /** Hard ceiling on the TIP shots. Expires -> move on; LEAVE is already banked. */
    public static double SHOOT_BUDGET_MS = 8000;

    /**
     * POLLEN fired at the upward CELL to tip the HIVE.
     *
     * <p>Three, not four, and the reason is in the manual: field setup stages <b>3 NECTAR in each
     * upward-facing CELL</b> (TU13 10.3.1), so three of our four pre-loads finish the job. The
     * fourth is then free to go into the CELL that comes up AFTER the tip, where it is worth 2
     * points at the end of the match and counts toward a second tip in TELEOP.
     */
    public static int SHOTS_FOR_TIP = 3;

    /**
     * Pause after the tip shots before firing again.
     *
     * <p>Required by TU13 10.5.1: "LAUNCHING at the downward-facing CELL while a HIVE is tipping
     * may disrupt its movement and may result in the TIP not being achieved." The HIVE is
     * bi-stable and takes a moment to fall over; firing into it mid-swing can cost the 20 points
     * we just earned.
     */
    public static double TIP_SETTLE_MS = 900;

    /** Hard ceiling on the spare shot after the tip. */
    public static double SPARE_BUDGET_MS = 5000;

    /**
     * Flywheel speed held during init, rpm. The auto knows where it shoots from, so unlike TeleOp
     * it need not guess: 43 in at the 62-degree hood is 1642 rpm.
     */
    public static double PRE_SPIN_RPM = 1650;

    /** Hard ceiling on each drive. */
    public static double DRIVE_BUDGET_MS = 6500;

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
        feeder.setAimGate(aim::isAimedForShot);       // each ball also waits for the turret

        // The turret starts wherever it was left. On the CR-servo path there is no sensor to say
        // otherwise, so this declaration IS the turret's reference for the whole match: place it
        // pointing straight forward before pressing INIT.
        turret.zeroHere();
        turret.enable();

        hiveTracker.setManualExposure();

        // Pre-aim open loop at where the HIVE is before anyone has tipped it, so the turret is
        // roughly there before vision has to find it. Vision takes over the moment it sees a
        // cluster; this only saves the slew.
        // hiveNominalY(), not the raw constant: Hive.NOMINAL_FIELD_Y is the RED HIVE's Y and
        // blue's mirrors about the field centre line, so for blue the constant pre-aimed the
        // turret at the OPPONENT's HIVE -- about 65 degrees wrong, and the search then had to find
        // the right one having been sent the wrong way first.
        double dx = RobotConstants.Hive.NOMINAL_FIELD_X - startPose().x();
        double dy = hiveNominalY() - startPose().y();
        turret.setTargetFieldAngleRad(Math.atan2(dy, dx), startPose().heading());

        // Centre the search sweep on that pre-aim, so if the HIVE is not in frame at START the
        // turret hunts around where it should be instead of around turret zero. This is what makes
        // an approximate NOMINAL_FIELD_X/Y good enough: it only has to get the search started.
        aim.setSearchCentreRad(Math.toRadians(turret.getTargetAngleDeg()));

        // We fire POLLEN in auto: the pre-loads are POLLEN and the colour sensor cannot see into
        // the hopper before anything has moved. Saying so lets the flywheel spin to the right
        // speed during init instead of waiting for a reading after START.
        aim.setAssumedBall(BallType.POLLEN);

        // SPIN UP AND PRE-AIM DURING INIT, BUT DO NOT HUNT.
        //
        // Init is unlimited, and with searching enabled a turret that cannot see the HIVE sweeps
        // its whole 419-degree travel for as long as the drivers take to set up. That throws away
        // the open-loop pre-aim computed just above AND runs the dead-reckoned angle estimate
        // through hundreds of degrees of travel before the match has even started -- on an axis
        // with no position sensor. Re-enabled in start().
        aim.setSearchEnabled(false);

        // The shot is taken from the clear pose now, about 43 in out, which wants ~1640 rpm. The
        // auto knows that, unlike TeleOp, so it does not have to guess -- and the shooter cannot
        // brake, so starting ABOVE the needed speed means waiting for it to coast down.
        aim.setPreSpinRpm(PRE_SPIN_RPM);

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
        telemetry.addLine("Shoots from HERE (43 in, measured), then LEAVEs, then parks.");
        telemetry.addLine();
        telemetry.addData("Aim", aim.getReadinessText());
        String fault = shooter.getFaultText();
        if (fault != null) telemetry.addLine("!! " + fault);
        telemetry.update();
    }

    // ==============================================================================================
    // The routine
    // ==============================================================================================

    /**
     * LEAVE, then shoot from there, then park.
     *
     * <h2>Why the shot is NOT taken from the start pose (changed 2026-12-11)</h2>
     * The 62-degree hood cannot reach the CELL from the start pose, and no RPM fixes it. The
     * upward CELL's aim point is about 26 in above the muzzle, and from the start pose the HIVE
     * is only <b>23.2 in</b> of floor distance away -- so the ball is <b>still climbing, about 21
     * degrees above horizontal</b>, when it gets there. The CELL is a 12 in deep slot whose tube
     * axis wants the ball arriving roughly 30 degrees <i>descending</i>. It cannot go in. The RPM
     * was never the problem: 1561 rpm is comfortably inside range.
     *
     * <p>From the clear pose it is <b>43.1 in</b> away, the ball arrives <b>34 degrees
     * descending</b> -- 4 degrees off the tube axis -- and it needs 1642 rpm. That is a good shot.
     *
     * <p>Reordering costs nothing: these are exactly the same two drive paths, resequenced. And it
     * is better in two further ways. LEAVE's 3 points are banked BEFORE the shoot phase can eat
     * the clock, and G409 -- do not catch an element released by a tipping HIVE -- is easier to
     * satisfy when the robot is already clear before the POLLEN go in.
     *
     * <p>Confirm on the field that the clear pose still has line of sight to the CELL. It is 22 in
     * along field Y from the start pose, so the turret comes round by about 25 degrees, which is
     * well inside its travel and inside the search arc.
     */
    /**
     * Tip from the start pose, then LEAVE, then park.
     *
     * <h2>Why it shoots first again (changed back 2026-12-13)</h2>
     * On 11 December this ran LEAVE first, because {@code Hive.NOMINAL_FIELD_X/Y} implied the
     * HIVE was only 23.2 in from the start pose -- close enough that at the 62-degree hood the
     * ball would still be CLIMBING when it arrived, which no RPM can fix.
     *
     * <p>The team then put a tape measure on it: the real floor distance from the muzzle to the
     * upward CELL at the start pose is <b>43 in</b>. The constant was 20 inches wrong, not the
     * geometry. At 43 in the ball arrives <b>34 degrees descending</b> -- 4 degrees off the tube's
     * axis -- at about 1690 rpm. That is a good shot, and it is the only distance on this route
     * anyone has actually measured.
     *
     * <p>So the shot is taken where we KNOW it works. The clear pose is 22 in further along field
     * Y and nobody has measured its distance; at the 62-degree hood the usable window closes at
     * about 76 in (set by the CELL's 14 in vertical opening over a 12 in deep tube), so a clear
     * pose that happens to land beyond that would silently stop scoring. Measured beats inferred.
     *
     * <h2>Why three shots and not four</h2>
     * Field setup stages <b>3 NECTAR in each upward-facing CELL</b> (TU13 10.3.1), so three
     * pre-loads tip it. A fourth into the same CELL before it tips just joins a pile that is about
     * to be dumped on the floor.
     *
     * <h2>Why the tracker is reset after the tip</h2>
     * A tip swaps which CELL faces up, and the two CELLS of one HIVE are DIFFERENT APRILTAG
     * CLUSTERS -- RED SCORING and RED AUDIENCE (TU13 9.2: "Each HIVE consists of 2 CELLS").
     * HiveTracker deliberately locks onto one cluster and ignores the other, so without
     * {@code resetEstimate()} the turret would keep aiming at the CELL that had just rotated away,
     * downward and empty, and nothing in the code would notice.
     *
     * <h2>Why there is no second tip</h2>
     * There is one HIVE per alliance (TU13 9.2) and the CELL that comes up after a tip comes up
     * EMPTY -- the NECTAR that made the first tip cheap went to the floor with it. A second tip
     * needs the full count with no NECTAR help, from a robot with one POLLEN left and 4 more in
     * its GARDEN, under G407's limit of 4 CONTROLLED at a time. That is two collection trips in
     * the 20 seconds that remain. The spare clock is better spent arriving in the LOADING ZONE
     * already loaded, which turns into a TELEOP tip instead.
     */
    private Command routine() {
        return sequential(
                label("1 tip: " + SHOTS_FOR_TIP + " POLLEN from the start pose"),
                // race: whichever finishes first ends the phase. The volley normally wins; the
                // timer wins if vision never acquires or the flywheel never settles, and the
                // robot still LEAVEs and PARKs for 8.
                race(
                        sequential(
                                feeder.resetCountCommand(),
                                waitUntil(aim::isReadyToFire),
                                instant(() -> feeder.startVolley(SHOTS_FOR_TIP)),
                                waitUntil(() -> !feeder.isVolleyActive())),
                        waitMs(SHOOT_BUDGET_MS)),
                instant(feeder::cancelQueued),

                label("2 let the HIVE finish tipping"),
                waitMs(TIP_SETTLE_MS),

                // The other CELL is facing up now, and it is a different tag cluster.
                instant(hiveTracker::resetEstimate),

                label("3 spare POLLEN into the fresh CELL"),
                race(
                        sequential(
                                waitUntil(aim::isReadyToFire),
                                instant(() -> feeder.startVolley(RobotConstants.Feed.VOLLEY_BALLS)),
                                waitUntil(() -> !feeder.isVolleyActive())),
                        waitMs(SPARE_BUDGET_MS)),
                instant(feeder::cancelQueued),

                label("4 clear the HIVE and LEAVE"),
                // Intake on from here: the robot has to drive anyway, so it sweeps whatever is in
                // its path and ends AUTO already loaded, which turns into a TELEOP tip instead of
                // a wasted cycle. G407 caps CONTROL at 4 and the robot has at most 1 left.
                instant(() -> feeder.manualIntake(Intake.MAIN_POWER)),
                drive(startPose(), clearPose()),

                label("5 park"),
                drive(clearPose(), parkPose()),

                label("DONE"),
                instant(this::parkEverything));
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
        follower.stop();               // else Pedro keeps driving the last path after DONE
        feeder.manualIntake(0);        // the park drive leaves it running on purpose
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
        // Hunting was disabled for init (see init()); the match needs it.
        aim.setSearchEnabled(true);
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
        telemetry.addData("Shooting", feeder.isRapidFiring() ? "FIRING ALL BALLS"
                : feeder.getLastBurstEnd());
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
