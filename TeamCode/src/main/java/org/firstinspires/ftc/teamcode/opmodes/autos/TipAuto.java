package org.firstinspires.ftc.teamcode.opmodes.autos;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.AimController;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.pedro.PedroConstants;
import org.firstinspires.ftc.teamcode.subsystems.BallSorter;
import org.firstinspires.ftc.teamcode.subsystems.Feeder;
import org.firstinspires.ftc.teamcode.subsystems.Flower;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.PedroOdometry;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.BallType;
import org.firstinspires.ftc.teamcode.util.StartCheck;
import org.firstinspires.ftc.teamcode.vision.BiobuzzTags;
import org.firstinspires.ftc.teamcode.vision.HiveTracker;

import java.util.function.BiFunction;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

/**
 * The competition autonomous: <b>two HIVE TIPS, then park</b>. 30 seconds, one button.
 *
 * <h2>What it does, in order (the team's plan, 2026-12-18)</h2>
 * <ol>
 *   <li><b>Volley 1</b>: the 4 pre-loaded POLLEN, from the start pose, without moving. With the
 *       3 NECTAR the field staged in the upward CELL, that is <b>TIP 1</b>.</li>
 *   <li><b>The GARDEN, in ONE smooth path</b> (2026-12-18 evening, team: "pick up the garden balls
 *       before the balls from the tip come down"): straight up off the wall, the 90 deg left turn
 *       once the corners are clear, back down onto the wall line and dead straight along it until
 *       the front reaches the red wall. Was three stop-and-go legs plus the sweep. Flywheel OFF
 *       and braked; intake AND transfer on, so all 4 POLLEN are pulled right in.</li>
 *   <li><b>3 in off both walls</b>, still collecting.</li>
 *   <li><b>Up to the rear-wall FLOWER</b>. Intake + transfer stay on until the robot FACES the
 *       FLOWER (team: "the garden balls come out before it intakes it all the way"); the arm comes
 *       out on the way in; the robot stops 12 in short, then <b>drives 22 cm forward</b> with
 *       the arm in the FLOWER (team).</li>
 *   <li><b>Volley 2</b>, from that forward spot: the 4 garden POLLEN. The old spot, 8.7 in closer
 *       to the HIVE, shot low (team: "needs more distance").</li>
 *   <li><b>Take the FLOWER's 4 POLLEN</b>: intake AND transfer for {@link #FLOWER_EXTRACT_MS}
 *       (team: 5-6 s), flywheel off; then the arm back up with the intake still on.</li>
 *   <li><b>Volley 3</b>, same spot. Volleys 2 + 3 are the 8 POLLEN that <b>TIP 2</b>.</li>
 *   <li><b>Park</b>: a straight slide to just inside the red LOADING ZONE (tile A5).</li>
 * </ol>
 *
 * <h2>Why the robot does not turn 180 at the FLOWER</h2>
 * The plan as first written turned 180 to collect and 180 back to shoot. Simulated, that is 32.5 s,
 * so the second tip would still be in the air when AUTO ends; and spinning in place with the nose
 * 5 in off the wall swings a corner (12.7 in from the centre) through the FLOWER itself. The turret
 * already reaches the HIVE while the robot faces the FLOWER: -157 deg, inside the -250 deg stop the
 * team measured. Not turning saves the two turns AND the re-acquire before volley 3, 4.6 s in all.
 * Expected total: about 28.5 s.
 *
 * <h2>The clock</h2>
 * The 2-tip starts only if what is left after volley 1 covers its expected cost
 * ({@link #twoTipCostMs()}), and only if the camera has seen the HIVE (with no sighting nothing can
 * be fired, so driving out for balls would only lose the park). Time is NOT held back for the park:
 * TIP 2 is worth 20, PARK 5. Otherwise it clears the HIVE for LEAVE and parks.
 *
 * <h2>Every drive</h2>
 * Built when it starts, from where the robot actually is ({@code lazy}), raced against a timeout so
 * a wedged path cannot eat the match, and ended with {@code follower.hold(...)} so the follower is
 * never left chasing a dead path.
 *
 * <h2>DRY RUN</h2>
 * GP1 TRIANGLE at INIT: every path is driven with the shooter, feeder, intake and flower dead. It
 * resets to OFF on every INIT, so a dry run can never leak into a match.
 */
public abstract class TipAuto extends OpMode {

    // ==============================================================================================
    // Per-alliance geometry. Override in the Red/Blue subclasses.
    // ==============================================================================================

    /** Where the robot is placed, and where it fires volley 1 from without moving. */
    protected abstract Pose startPose();

    protected abstract RobotConstants.Alliance alliance();

    /**
     * How far to strafe, in field inches along Y, to clear the HIVE footprint and cross the LEAVE
     * line. Positive is field +Y. Sign flips between alliances.
     *
     * <p>Only used on the <b>fallback</b> path, when there was no time for a collection trip. On a
     * full run the drive to {@link #pickupPose()} clears the HIVE and crosses the line by itself.
     */
    protected abstract double clearOffsetYIn();

    /** End of the GARDEN sweep: against the red wall, having swept the bottom edge of tile A1. */
    protected abstract Pose gardenEndPose();

    /**
     * At the rear-wall FLOWER, FACING it, intake at its slot. Volley 2, the flower pickup and
     * volley 3 all happen here without the robot moving.
     */
    protected abstract Pose flowerPose();

    /**
     * After the GARDEN: a few inches toward the middle, off both walls, so the turn for the FLOWER
     * has room for the corners. See TipAutoRed.GARDEN_CLEAR.
     */
    protected abstract Pose gardenClearPose();

    /**
     * Bezier control points for the drive from the GARDEN end up to the FLOWER. The robot curves
     * up the open corridor between the red-wall FLOWER and the red end of the HIVE frame instead
     * of cutting the frame's corner. See TipAutoRed.FLOWER_ROUTE_C1.
     */
    protected abstract Pose[] flowerRouteControls();

    /**
     * Fallback only: the robot passes here between {@link #clearPose()} and the park, so the
     * slide goes around the HIVE frame, not through it.
     */
    protected abstract Pose fallbackParkViaPose();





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
     */
    protected Pose clearPose() {
        return POSES.of(startPose().x(), startPose().y() + clearOffsetYIn(),
                Math.toDegrees(startPose().heading()));
    }

    /**
     * Final parking spot. <b>This is NOT the start pose, and it must not be.</b>
     *
     * <p>It used to return {@code startPose()}, which worked only because the start pose was itself
     * (illegally) sitting in the LOADING ZONE. Now that the start pose is a legal one against a wall
     * in column C, driving back to it earns <b>nothing</b>: PARK is scored for being "at least
     * partially in its ALLIANCE'S LOADING ZONE" (Manual 10.5.4), and <b>Team Update 14, 17 Dec 2026,
     * narrowed that from "the" LOADING ZONE to "its"</b> -- a red robot must finish in the RED zone
     * on tile A5 specifically.
     *
     * <p>So the two poses are different places and the routine needs both: start against a wall
     * where G304 allows it, finish on tile A5 where PARK is scored. Subclasses give the park pose.
     */
    protected abstract Pose parkPose();

    protected static final PoseFactory POSES = PoseFactory.degrees();

    // ==============================================================================================
    // Switches
    // ==============================================================================================

    /**
     * Follow every path with the shooter, feeder, intake and flower <b>dead</b>.
     *
     * <p>This is how you find out where the routine actually drives without putting 12 balls in the
     * air to do it. The turret still tracks and the telemetry still reports, so you also get to
     * watch whether the turret can hold the HIVE from the far pickup before it matters.
     *
     * <p><b>Toggle it with GP1 TRIANGLE at INIT</b> -- there is no dashboard on this robot, so a
     * compile-time-only switch would mean a rebuild and a re-install between the dry run and the
     * real one, standing at the field. The routine is built in {@code start()}, so the value the
     * toggle leaves here is the one the whole match uses.
     */
    public static boolean DRY_RUN = false;

    /** How long each volley "takes" in a dry run: a real 4-ball volley is about 2.6 s. */
    public static double DRY_RUN_VOLLEY_MS = 2600;

    /**
     * After a tip, pin our alliance's OTHER cluster by name instead of letting vision re-choose.
     *
     * <p>Deterministic, and wrong in exactly one case: if the HIVE did not tip, every remaining
     * ball is aimed at the CELL facing the floor. Off until you trust the tip. See the class
     * javadoc.
     */
    public static boolean PIN_OTHER_CELL_AFTER_TIP = false;

    /**
     * Deploy the flower intake for trip 2's collection. On = what the routine was asked for.
     *
     * <p>Worth knowing before you run it: <b>ApexAimTeleOp holds the flower at STOW for the whole
     * match</b> ("for now the flower stays folded up all match"), so a deployed flower has never
     * been driven for ten seconds in a real routine. If it stalls at the INTAKE position -- which
     * the team has already seen it do -- that is a torque servo loaded for the rest of autonomous.
     * Turn this off and trip 2 still runs; it just collects with the main roller alone.
     */
    public static boolean USE_FLOWER = true;

    /**
     * Run the 2-tip (GARDEN, FLOWER, two more volleys). Off = shoot 4, clear the HIVE, park.
     */
    public static boolean COLLECT_TRIPS = true;


    /**
     * How long the robot stays with its nose on the red wall, intake on, for the corner ball, ms.
     * 750 until 2026-12-18 evening; 500 now that the intake AND belt keep running through the
     * back-off and the start of the drive to the FLOWER anyway.
     */
    public static double GARDEN_SWEEP_MS = 500;

    /**
     * The GARDEN path (one Bezier curve, then the straight sweep, followed without stopping): its
     * first control point is this far straight ahead of the start, inches. With
     * {@link #GARDEN_TURN_FROM}/{@link #GARDEN_TURN_TO} it keeps every corner at least 3.4 in off
     * the audience wall while turning (the old 5 in up / 10 in across route: 1.3 in), checked with
     * Pedro's own heading schedule and with the turn running 8 % early or late. Change one of the
     * three, re-check all three.
     */
    public static double GARDEN_LIFT_IN = 16.0;
    /** Second control point: this far before the sweep start, on the wall line, inches. */
    public static double GARDEN_C2_BACK_IN = 2.0;
    /**
     * Where the straight GARDEN sweep runs, inches: + = pressed INTO the audience wall, - = OFF it.
     * Was +1.0 (aimed 1 in into the wall). Team, 2026-12-18 night: "when it turns and goes to the
     * garden it keeps hitting the wall and goes out of bounds so change that to be like 1.5 inches
     * in" -- moved 1.5 in toward the field, so the robot's side now runs 0.5 in OFF the wall.
     * Not further: the GARDEN POLLEN are 2.8 in balls touching the wall (official CAD, centres
     * 1.4 in out), so with the side 1.5 in off the wall they would be outside the robot's edge.
     */
    public static double GARDEN_WALL_PRESS_IN = -0.5;
    /** The 90 deg turn starts this far along the curve (0..1); straight up off the wall before it. */
    public static double GARDEN_TURN_FROM = 0.25;
    /** ...and is finished by this far along it. */
    public static double GARDEN_TURN_TO = 0.50;
    /**
     * The GARDEN path starts by rising off the wall, which barely shortens the distance to its
     * end, so the "stuck far from the end" test waits this long before it may fire, ms.
     */
    public static double GARDEN_STUCK_GRACE_MS = 1000;

    /**
     * Transfer belt power while COLLECTING (GARDEN, and at the FLOWER):
     * {@code Feed.TRANSFER_WITH_INTAKE_POWER}, the 40 % the team picked in T20 for "intake on,
     * transfer on" -- moves balls up gently.
     */
    public static double COLLECT_TRANSFER_POWER = RobotConstants.Feed.TRANSFER_WITH_INTAKE_POWER;

    /**
     * The belt only runs while the flywheel is OFF and slower than this, rpm. With no kicker the
     * belt pushes balls straight into the wheel, and a spinning (or still coasting) wheel would
     * fire each one the moment it got there -- across the field, mid-drive. The wheel is braked
     * when collecting starts, so this opens about a second later.
     */
    public static double COLLECT_WHEEL_MAX_RPM = 300;

    /**
     * When collecting stops, the belt runs BACKWARD this long (intake still pulling in) before the
     * flywheel comes back on, ms. The belt has pushed the top ball against the stopped wheel; a
     * wheel spinning up under it would flick it out slow. 150 ms at 40 % is about an inch.
     */
    public static double COLLECT_BACKOFF_MS = 150;

    /** "Facing the FLOWER": within this many degrees of the FLOWER heading. */
    public static double FACING_FLOWER_DEG = 10.0;

    /**
     * The last part of the GARDEN run is dead straight along the wall for this far, inches. The
     * GARDEN is 23 in long, so 26 starts the straight run 3 in before the first POLLEN.
     */
    public static double SWEEP_RUN_IN = 26.0;

    /**
     * At the end of a drive the follower holds the TARGET if the robot got within this many
     * inches (so the last inch and the last few degrees still get corrected while it shoots), and
     * holds where it IS if it stopped further short than that (it is stuck on something: holding
     * the target would keep shoving).
     */
    public static double HOLD_TARGET_WITHIN_IN = 3.0;

    /**
     * Extra drive time allowed per inch of leg, on top of 1.5 s, when that beats
     * {@link #DRIVE_BUDGET_MS}. 45 ms/in = an average of about 22 in/s: the 127 in GARDEN-to-FLOWER
     * leg gets 7.2 s, the 26 in GARDEN run 2.7 s, the park 3.0 s. See legBudgetMs().
     */
    public static double DRIVE_MS_PER_IN = 45;

    /**
     * A leg is done, not cut off, once the robot has been still this long within
     * {@link #HOLD_TARGET_WITHIN_IN} of its end. That is the GARDEN run with the nose on the red
     * wall: if odometry reads even 1 in short, Pedro never reaches the end of the path (it needs
     * 97.5 %, 0.65 in from the end on that 26 in leg) and the robot would shove the wall until
     * the cut-off. The hold that follows finishes any last inch.
     */
    public static double STALL_MS = 300;

    /**
     * Anti-push guard (see stopPushing()). A robot that is holding a point more than
     * {@link #PUSH_GIVE_UP_IN} away and has not moved {@link #PUSH_STILL_IN} in this long is
     * pressing on something it cannot move: a wall, the FLOWER, another robot, or odometry that
     * reads short. The follower then holds where the robot IS. In the first dry run (2026-12-18) a
     * hold like that drove into the FLOWER until the wall dented: Pedro's hold pushes about 0.19
     * power per inch of error past 2.5 in.
     */
    public static double PUSH_GIVE_UP_MS = 500;
    /** See {@link #PUSH_GIVE_UP_MS}. Same 1 in as "arrived". */
    public static double PUSH_GIVE_UP_IN = 1.0;
    /** See {@link #PUSH_GIVE_UP_MS}. Bigger than odometry jitter while the wheels slip. */
    public static double PUSH_STILL_IN = 0.25;

    /**
     * On the curved drive up to the FLOWER the 90 deg turn is finished by this fraction of the
     * path, then the heading holds at 90. Finishing early keeps the robot square (18 in wide, not
     * 25) while it passes the HIVE frame: about 9.4 in clear of the frame and 9.4 in clear of the
     * red-wall FLOWER, against 2.5 in INTO the frame on the old straight line. Searched together
     * with TipAutoRed.FLOWER_ROUTE_C1/C2: change one, re-check the other.
     */
    public static double FLOWER_TURN_DONE_AT = 0.50;

    /**
     * The hold guard only reports BLOCKED when it gave up more than this far from its point. Under
     * 2.5 in Pedro's hold asks for 0.07 power per inch, which static friction can resist with
     * nothing in the way, so a stop that short is friction, not a wall (review, 2026-12-18).
     */
    public static double PUSH_REPORT_IN = 2.5;

    /** Longest wait for the robot to really arrive at the FLOWER before shooting/collecting. */
    public static double SETTLE_MAX_MS = 600;

    /**
     * The burst mode every auto volley uses, pinned at INIT: true = ACCURATE (each ball waits for
     * the wheel to recover), the team's choice of 2026-12-15 and the compiled default.
     *
     * <p>Pinned because {@code Feed.WAIT_FOR_RECOVERY} is a mutable global that GP2 L3 in TeleOp and
     * T22's settings both flip, and nothing puts it back. Without this, the auto's volleys would run
     * in whatever mode the last op-mode left. The previous value is restored in stop(), so TeleOp
     * behaves exactly as it did before the auto ran.
     */
    public static boolean AUTO_WAIT_FOR_RECOVERY = true;

    /**
     * Intake AND transfer running at the FLOWER, ms. Team, 2026-12-18: "the bot has to move 22 cm
     * forward and wait 5-6 seconds keeping the intake and transfer running and then shooting".
     * The belt waits for the wheel to stop (about the first second), the intake runs throughout.
     */
    public static double FLOWER_EXTRACT_MS = 5000;

    /**
     * The belt stops (and backs off) and the flywheel comes back on this long BEFORE the FLOWER
     * pickup ends, ms; the intake keeps pulling in. The wheel then spins up during that and the
     * arm going back up, so volley 3 does not wait for it.
     */
    public static double SPINUP_LEAD_MS = 500;

    /**
     * Team, 2026-12-18 night: shoot "from the left side of the flower". The shooting spot (volleys
     * 2 AND 3) is this far to the robot's LEFT of the old FLOWER stop, inches: one robot width, so
     * the robot is beside the FLOWER, not in front of it, and 18 in further from the HIVE.
     */
    public static double SHOOT_SPOT_LEFT_IN = 18.0;

    /**
     * Team, 2026-12-18 night: "the flower intake is to the side so instead of going straight
     * middle into the bot should be 5.25 inches to the left". Inches, robot's left.
     */
    public static double FLOWER_ARM_OFFSET_IN = 5.25;

    /**
     * After the FLOWER pickup the arm lifts for this long with the robot STILL, before it backs
     * out of the FLOWER (the intake stays on until FLOWER_RETRACT_MS), ms.
     */
    public static double FLOWER_LIFT_BEFORE_MOVE_MS = 600;

    /** Volley 3 stops when this much of the 30 s is left, so the park always happens, ms. */
    public static double PARK_RESERVE_MS = 1600;

    /**
     * The FLOWER pickup ends early when only this much of the 30 s is left, ms: the arm lift, the
     * drive back, volley 3 and the park still have to fit (team: "it has to be 2 tip").
     */
    public static double AFTER_EXTRACT_MS = 6500;

    /** Go into the FLOWER only if at least this much is left after volley 2, ms. */
    public static double FLOWER_MIN_LEFT_MS = 9000;

    /** Team, 2026-12-18: from the 12 in stop, "the bot has to move 22 cm forward". Inches. */
    public static double FLOWER_FORWARD_IN = 22.0 / 2.54;

    /**
     * The arm starts coming out when the robot is this close to the 12 in stop, inches: the front
     * is then about 20 in from the FLOWER, and the arm (about 6 in long) is all the way down well
     * before the robot drives in. Saves standing still while it moves.
     */
    public static double FLOWER_ARM_EARLY_IN = 8.0;

    /** STOW -> INTAKE takes this long (144 deg of torque servo, about 0.6-0.7 s). ms. */
    public static double FLOWER_DEPLOY_MS = 700;

    /**
     * After the FLOWER pickup the arm goes back to STOW with the main intake STILL RUNNING, for
     * this long, and only then does the intake stop. Team, 2026-12-18: "when we do the flower
     * intake the actual intake also has to be on until it goes back up". 144 deg of torque-servo
     * travel is about 0.6-0.7 s; 1 s covers it. If the arm is slower than that, make it bigger.
     */
    public static double FLOWER_RETRACT_MS = 1000;

    /**
     * The turret power cap this routine runs with, pinned at INIT: the same
     * {@code MATCH_MAX_POWER} (0.40) that APEX TeleOp 2.0 and T22 use. Pinned because
     * {@code MAX_POWER} is a mutable global and an op-mode whose {@code stop()} was skipped could
     * otherwise leave a different value behind.
     */
    public static double TURRET_CAP = RobotConstants.Turret.MATCH_MAX_POWER;

    // ==============================================================================================
    // Budget. Tunable. These are ceilings, not plans: a phase that finishes early hands its
    // leftover time to the next one, which is the whole reason the routine can fit three volleys
    // on a good run and still park on a bad one.
    // ==============================================================================================

    /**
     * Ceiling on volley 1. Generous because the flywheel and the aim are already settled from init,
     * so this normally costs a fraction of it -- and because if the HIVE is in view but the turret
     * is still slewing, this is the only phase that can afford to wait.
     */
    public static double SHOOT_BUDGET_MS = 5500;

    /**
     * Ceiling on volleys 2 and 3, which follow a drive and need a re-acquire first.
     *
     * <p>Must stay ABOVE what a volley really costs, or it stops being a safety net and starts
     * being the thing that ends the burst. A volley after a drive simulates at 5.25 s: up to 2 s
     * for the turret to finish slewing and re-acquire, then {@code VOLLEY_MAX_MS} (3000) plus
     * {@code AFTER_LAST_MS} (250) for the balls. At the 4500 this was first written with, the race
     * timer beat the 4th ball out of the robot on every single volley.
     */
    public static double VOLLEY_BUDGET_MS = 6000;

    /**
     * Shortest cut-off for a drive leg; a long leg gets more, see {@link #DRIVE_MS_PER_IN}.
     *
     * <p>Was a flat 4500 for every leg. The GARDEN leg ends with the nose on the red wall, and Pedro
     * only calls a 26 in path finished at 97.5 % (0.65 in from the end), so an odometry that reads
     * even 1 in short has the robot shoving the wall until the cut-off. 2500 caps that at about
     * 1.5 s lost instead of 3.5. Every short leg in the closed-loop sim finished well inside it.
     */
    public static double DRIVE_BUDGET_MS = 2500;

    // ==============================================================================================

    /** Where the robot was when it last moved, and when -- see trackMotion(). */
    private Pose lastSeenPose;
    private long lastMoveNano;

    /** The point the follower is holding, or null while it follows a path -- see stopPushing(). */
    private Pose holding;
    /** Where the robot was when its POSITION last changed by PUSH_STILL_IN, and when. */
    private Pose stillRef;
    private long stillSinceNano;
    /** How many times stopPushing() gave up a hold. Shown on the Driver Station. */
    private int pushStops;

    /** The belt ran forward since collecting last started (so it is worth backing it off). */
    private boolean beltRan;
    /** What collecting is doing, for the Driver Station. */
    private String collectText = "off";
    /** The flower arm was sent out this run, and when. */
    private boolean armIsOut;
    private long armOutNano;
    /** When the arm was sent back up at the FLOWER. */
    private long armInNano;

    /** WAIT_FOR_RECOVERY as found at INIT, put back in stop(). */
    private Boolean savedWaitForRecovery;

    private Follower follower;
    private PedroOdometry odometry;
    private HiveTracker hiveTracker;
    private Turret turret;
    private Shooter shooter;
    private BallSorter ballSorter;
    private Feeder feeder;
    private Flower flower;
    private AimController aim;

    private String step = "init";
    private String skipped = "";
    private int tips;
    private int volleys;
    private long startNano;
    private boolean started;
    private boolean prevDryToggle;

    /** Last MEASURED field position of the CELL, kept across a {@code resetEstimate()}. */
    private double hiveX, hiveY;
    private boolean haveHiveFix;

    private double elapsedSec() {
        return started ? (System.nanoTime() - startNano) / 1e9 : 0;
    }

    private double remainingMs() {
        return 30000 - elapsedSec() * 1000.0;
    }

    /**
     * Whether to go for the second tip, decided when volley 1 is done (Ivy's {@code conditional}
     * reads its supplier at start, verified in the 1.1.1 bytecode).
     */
    private boolean goForTwoTip() {
        if (!COLLECT_TRIPS) {
            skipped = "2-tip: COLLECT_TRIPS is off";
            return false;
        }
        if (!haveHiveFix && !DRY_RUN) {
            skipped = "2-tip: camera never saw the HIVE, nothing can fire";
            return false;
        }
        if (remainingMs() < twoTipCostMs()) {
            skipped = String.format("2-tip: %.1f s left, it needs %.1f",
                    remainingMs() / 1000.0, twoTipCostMs() / 1000.0);
            return false;
        }
        return true;
    }

    private Command label(String name) { return instant(() -> step = name); }

    // ==============================================================================================
    // Init
    // ==============================================================================================

    @Override
    public void init() {
        // A dry run must never leak into a match. DRY_RUN is static, and statics survive from one
        // run of an op-mode to the next in the same app session, so without this a dry run done
        // earlier would still be on when the real match is started. Every INIT starts LIVE.
        DRY_RUN = false;

        Scheduler.reset();
        RobotConstants.alliance = alliance();
        RobotConstants.Turret.MAX_POWER = TURRET_CAP;   // see TURRET_CAP
        savedWaitForRecovery = RobotConstants.Feed.WAIT_FOR_RECOVERY;
        RobotConstants.Feed.WAIT_FOR_RECOVERY = AUTO_WAIT_FOR_RECOVERY;   // see AUTO_WAIT_FOR_RECOVERY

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
        flower = new Flower(hardwareMap);
        // STOW from INIT on, live or dry run (team, 2026-12-18: "the flower intake has to go to the
        // stow position when we start it not when we are actually using it"). Up and powered for
        // the whole drive, so it cannot flop over on the way to the FLOWER. Moving a servo during
        // the pre-match INIT is legal; G403 only forbids powered movement between AUTO and TELEOP.
        if (USE_FLOWER) flower.stow();
        aim = new AimController(odometry, hiveTracker, turret, shooter, ballSorter);
        feeder.setAimGate(aim::isAimedForShot);       // each ball also waits for the turret
        aim.setQuietWhenOff(true);   // flywheel OFF = no power at all (see AimController)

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
        aim.setFlywheelEnabled(!DRY_RUN);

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
        // GP1 TRIANGLE toggles the dry run, on the edge so one press is one flip. Done here rather
        // than only as a constant because there is no dashboard: without it, going from the dry run
        // to the real routine is a rebuild and an install while the field crew waits.
        boolean dryToggle = gamepad1.triangle;
        if (dryToggle && !prevDryToggle) DRY_RUN = !DRY_RUN;
        prevDryToggle = dryToggle;

        // Hold the flower at STOW all through INIT, live or dry run (team, 2026-12-18). Powered and
        // still, so the arm can be fitted pointing straight up ("stow is 90 degrees up").
        if (USE_FLOWER) flower.stow();

        // init() already set this once, but the toggle above can move it afterwards, and the
        // flywheel must actually be silent on a dry run rather than just reported as off.
        aim.setFlywheelEnabled(!DRY_RUN);

        follower.update();
        odometry.update();
        ballSorter.update();
        hiveTracker.update(odometry, turret.getAngleRad(), turret.getRateRadPerSec());
        aim.update();
        feeder.update();
        rememberHive();

        telemetry.addLine("TIP AUTO -- " + alliance() + (DRY_RUN ? "   *** DRY RUN ***" : ""));
        if (DRY_RUN) telemetry.addLine("Nothing fires or collects: each volley is a 2.6 s pause. The flower stays at STOW the whole run.");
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
                : DRY_RUN ? "off (dry run)" : "not commanded -- no target, so no solution");
        telemetry.addLine();
        telemetry.addData("Aim", aim.getReadinessText());
        telemetry.addLine();
        // G304 is checked from the pose every INIT. TipAutoRed.START sat inside the red LOADING
        // ZONE for weeks, described in its own javadoc as a "parking zone" -- which is exactly
        // what it was, the PARK spot, and G304.E bars starting there. Nothing could notice.
        telemetry.addLine(StartCheck.statusText(startPose().x(), startPose().y(), alliance()));
        telemetry.addLine();
        telemetry.addData("Plan", "shoot 4 > GARDEN > left of FLOWER: shoot 4 > into FLOWER, take 4 > back: shoot 4 > park");
        telemetry.addData("Expected", "%.1f s of 30", (3000 + twoTipCostMs() + 1500) / 1000.0);
        telemetry.addData("Flower", flower.status());
        telemetry.addData("GP1 TRIANGLE", DRY_RUN
                ? "DRY RUN is ON  -- press to arm the shooter"
                : "live -- press for a DRY RUN (drives the route, nothing fires)");
        String fault = shooter.getFaultText();
        if (fault != null) telemetry.addLine("!! " + fault);
        telemetry.update();
    }

    // ==============================================================================================
    // The routine
    // ==============================================================================================

    private Command routine() {
        return sequential(
                // ---- 1. The 4 pre-loads, from tile C1 without moving. -> TIP 1 --------------
                label("1 shoot 4 at C1"),
                volley(SHOOT_BUDGET_MS),
                instant(this::afterTip),

                conditional(this::goForTwoTip,
                        twoTip(),
                        // No time, or the HIVE was never seen: clear the HIVE for LEAVE, then park.
                        sequential(
                                label("2 clear the HIVE and LEAVE"),
                                driveTo(this::clearPose),
                                // Around the red end of the HIVE frame: the straight slide from
                                // here to PARK went through it.
                                passThrough(this::fallbackParkViaPose))),

                // ---- Park: a straight slide, keeping whatever heading the robot has. ---------
                label("8 park"),
                driveTo(this::parkKeepingHeading),

                label("DONE"),
                instant(this::parkEverything));
    }

    /**
     * The team's 2-tip plan, 2026-12-18: "shoot and make all balls. turn left 90 degrees. go
     * straight with intake on the whole time. go all the way to the barrier to take the garden
     * balls. go up to the other flower. shoot, take the flower balls, shoot those balls and it
     * should tip. then park in the zone by just touching it." -- without the two 180s at the
     * FLOWER; see the class javadoc for why.
     */
    private Command twoTip() {
        return sequential(
                // ---- 2. The GARDEN in ONE path: straight up off the wall, the 90 deg left turn once
                // the corners are clear, back down onto the wall line, dead straight along it to
                // the red wall. No stops in between (team: "pick up the garden balls before the
                // balls from the tip come down"). Flywheel OFF and braked from here: the belt runs
                // while collecting, and a spinning wheel would fire every ball it pushes up.
                label("2 GARDEN: up, turn, sweep to the wall"),
                instant(this::flywheelOffForCollect),
                deadline(
                        driveAlong(this::gardenSweepEnd, false, (from, to) -> gardenPath(from),
                                GARDEN_STUCK_GRACE_MS),
                        collecting()),
                race(collecting(), waitMs(GARDEN_SWEEP_MS)),

                // ---- 3b. Off both walls, toward the middle (team, run 2). Still collecting. -----
                label("3b 3 in off the walls"),
                deadline(passThrough(this::gardenClearPose), collecting()),

                // ---- 4. Up to the LEFT side of the FLOWER (team, 2026-12-18 night: "shoot from the
                // left side of the flower"), one robot width left of the old FLOWER stop. Intake +
                // transfer stay on until the robot faces the rear wall, then the belt backs off and
                // the flywheel comes back on for volley 2.
                label("4 drive to the left of the FLOWER"),
                deadline(
                        driveTo(this::shootSpotPose, true, this::flowerRouteControls,
                                FLOWER_TURN_DONE_AT),
                        sequential(
                                race(collecting(), waitUntil(this::facingFlower)),
                                stopCollecting(false))),
                instant(() -> collectAllOff(false)),          // if the drive ended first
                instant(this::recentreSearch),

                // ---- 5. Shoot the garden load from there. -------------------------------------
                label("5 shoot the garden load"),
                volley(VOLLEY_BUDGET_MS),

                // ---- 6 + 7. Arm DOWN, both intakes on, straight into the FLOWER; back to the same
                // spot; shoot (team: "go straight into the flower with both intakes on and down.
                // then shoots from the left side of the flower and then parks"). Skipped when
                // there is not time for it before the park.
                conditional(() -> remainingMs() > FLOWER_MIN_LEFT_MS,
                        flowerTrip(),
                        instant(() -> skipped = "FLOWER: too little time left, parking")));
    }

    /** 6 + 7: into the FLOWER for its 4 POLLEN, back to the left of it, shoot them (TIP 2). */
    private Command flowerTrip() {
        return sequential(
                label("6 arm down, straight into the FLOWER"),
                instant(this::flywheelOffForCollect),
                instant(this::armOut),
                race(collecting(), waitUntil(this::armReady)),
                deadline(driveTo(this::flowerInPose, false), collecting()),
                // Up to FLOWER_EXTRACT_MS, cut short so the lift, the drive back, volley 3 and the
                // park still fit.
                race(collecting(), waitMs(FLOWER_EXTRACT_MS),
                        waitUntil(() -> !DRY_RUN && remainingMs() < AFTER_EXTRACT_MS)),
                // Belt stops and backs off, flywheel back on (it spins up during the lift and the
                // drive back); the intake keeps pulling in. Arm UP with the intake still on (team:
                // "the actual intake also has to be on until it goes back up"); the robot only
                // backs out once the arm has been lifting for FLOWER_LIFT_BEFORE_MOVE_MS.
                stopCollecting(true),
                instant(this::armIn),
                race(intakeRunning(), waitMs(FLOWER_LIFT_BEFORE_MOVE_MS)),

                label("6b back to the left of the FLOWER"),
                deadline(
                        sequential(driveTo(this::shootSpotPose, true), waitUntil(this::armUp)),
                        intakeRunning()),
                instant(this::intakeOff),
                instant(this::recentreSearch),

                label("7 shoot the flower load -- TIP 2"),
                sequential(
                        race(volley(VOLLEY_BUDGET_MS),
                                // The park ALWAYS happens: the volley stops with this much left.
                                waitUntil(() -> !DRY_RUN && remainingMs() < PARK_RESERVE_MS)),
                        instant(() -> { if (!DRY_RUN) feeder.cancelQueued(); })),
                instant(this::afterTip));
    }

    /**
     * What the 2-tip is EXPECTED to cost after volley 1, for the go/no-go and the INIT screen.
     * A prediction, not the sum of the timeouts (those are 2-3x longer and would skip it every run).
     */
    private double twoTipCostMs() {
        // From the closed-loop sim of THIS sequence (2026-12-18 evening): about 20 s from the end of
        // volley 1 to the end of volley 3 on the normal plant. A little over that here, and still
        // GO after the slowest volley 1 (5.5 s budget, about 24.4 s left): TIP 2 is worth 20, the
        // park 5, so a slow robot is better off trying it.
        return 3500 + GARDEN_SWEEP_MS   // one path: up off the wall, turn, along it to the red wall
                + 500                    // 3 in off both walls
                + 4000                   // up to the left of the FLOWER
                + 3500                   // volley 2
                + FLOWER_DEPLOY_MS       // arm down
                + 1200                   // straight into the FLOWER
                + FLOWER_EXTRACT_MS      // intake + transfer in the FLOWER
                + FLOWER_LIFT_BEFORE_MOVE_MS
                + 1500                   // back to the left of the FLOWER
                + 3000;                  // volley 3 (wheel spun up on the way back)
    }

    /**
     * The whole GARDEN run as one path from where the robot is: a curve up off the wall and round
     * to the sweep start (turning only between {@link #GARDEN_TURN_FROM} and
     * {@link #GARDEN_TURN_TO}), then the straight sweep along the wall to the GARDEN end. One
     * Pedro path, so it is followed without stopping at the joins.
     */
    private Path gardenPath(Pose from) {
        Pose end0 = gardenEndPose();
        double h0 = from.heading();
        double h1 = end0.heading();
        // GARDEN_WALL_PRESS_IN toward the wall = to the robot's LEFT along the sweep, both alliances.
        double px = GARDEN_WALL_PRESS_IN * Math.cos(h1 + Math.PI / 2);
        double py = GARDEN_WALL_PRESS_IN * Math.sin(h1 + Math.PI / 2);
        Pose s0 = sweepStartPose();
        Pose sweep = POSES.of(s0.x() + px, s0.y() + py, Math.toDegrees(h1));
        Pose end = POSES.of(end0.x() + px, end0.y() + py, Math.toDegrees(h1));
        Pose c1 = POSES.of(from.x() + GARDEN_LIFT_IN * Math.cos(h0),
                from.y() + GARDEN_LIFT_IN * Math.sin(h0), Math.toDegrees(h0));
        Pose c2 = POSES.of(sweep.x() - GARDEN_C2_BACK_IN * Math.cos(h1),
                sweep.y() - GARDEN_C2_BACK_IN * Math.sin(h1), Math.toDegrees(h1));
        Path turn = curve(new Pose[]{from, c1, c2, sweep}).heading(Interpolator.piecewise()
                .until(GARDEN_TURN_FROM, Interpolator.constant(h0))
                .until(GARDEN_TURN_TO, Interpolator.linear(h0, h1))
                .until(1.0, Interpolator.constant(h1)));
        return path(turn, line(sweep, end).constant(h1));
    }

    /**
     * The GARDEN end as actually driven: {@link #gardenEndPose()} moved
     * {@link #GARDEN_WALL_PRESS_IN} toward the audience wall (the robot's left), the same shift
     * gardenPath() gives the sweep. It is also the point held at the end, so the hold does not
     * pull the robot sideways onto the wall after the sweep.
     */
    private Pose gardenSweepEnd() {
        Pose g = gardenEndPose();
        double h = g.heading();
        return POSES.of(g.x() + GARDEN_WALL_PRESS_IN * Math.cos(h + Math.PI / 2),
                g.y() + GARDEN_WALL_PRESS_IN * Math.sin(h + Math.PI / 2), Math.toDegrees(h));
    }

    /** {@link #FLOWER_FORWARD_IN} (22 cm) on from the FLOWER stop, same heading: arm in the FLOWER. */
    private Pose flowerForwardPose() {
        Pose f = flowerPose();
        return POSES.of(f.x() + FLOWER_FORWARD_IN * Math.cos(f.heading()),
                f.y() + FLOWER_FORWARD_IN * Math.sin(f.heading()),
                Math.toDegrees(f.heading()));
    }

    /** {@code inches} to the robot's LEFT of {@code p} (p's heading), same heading. */
    private Pose leftOf(Pose p, double inches) {
        return POSES.of(p.x() + inches * Math.cos(p.heading() + Math.PI / 2),
                p.y() + inches * Math.sin(p.heading() + Math.PI / 2),
                Math.toDegrees(p.heading()));
    }

    /** Volleys 2 and 3: {@link #SHOOT_SPOT_LEFT_IN} left of the FLOWER stop. Red: (30, 118.7). */
    private Pose shootSpotPose() {
        return leftOf(flowerPose(), SHOOT_SPOT_LEFT_IN);
    }

    /**
     * In the FLOWER: 22 cm on from the stop and {@link #FLOWER_ARM_OFFSET_IN} to the left, so the
     * arm (on the robot's right) lines up with the FLOWER. Red: (42.75, 127.4). Front 3.3 in off it.
     */
    private Pose flowerInPose() {
        return leftOf(flowerForwardPose(), FLOWER_ARM_OFFSET_IN);
    }

    /** Arm back to STOW, and when. */
    private void armIn() {
        if (USE_FLOWER) flower.stow();
        armInNano = System.nanoTime();
    }

    /** The arm has had {@link #FLOWER_RETRACT_MS} to get back up. */
    private boolean armUp() {
        return (System.nanoTime() - armInNano) / 1e6 >= FLOWER_RETRACT_MS;
    }

    /** Heading within {@link #FACING_FLOWER_DEG} of the FLOWER's. */
    private boolean facingFlower() {
        double err = Math.toDegrees(Math.abs(Math.IEEEremainder(
                flowerPose().heading() - follower.pose().heading(), 2 * Math.PI)));
        return err < FACING_FLOWER_DEG;
    }

    /** Within {@link #FLOWER_ARM_EARLY_IN} of the 12 in FLOWER stop. */
    private boolean nearFlowerStop() {
        Pose p = follower.pose();
        Pose f = flowerPose();
        return Math.hypot(f.x() - p.x(), f.y() - p.y()) < FLOWER_ARM_EARLY_IN;
    }

    /** Flower arm out, once. Live only: in a dry run it stays at STOW (team, 2026-12-18). */
    private void armOut() {
        if (!USE_FLOWER || DRY_RUN || armIsOut) return;
        flower.intake();
        armIsOut = true;
        armOutNano = System.nanoTime();
    }

    /** The arm is not out, or has had {@link #FLOWER_DEPLOY_MS} to get all the way down. */
    private boolean armReady() {
        return !armIsOut || (System.nanoTime() - armOutNano) / 1e6 >= FLOWER_DEPLOY_MS;
    }

    /** 2c: back down onto the wall line, {@link #SWEEP_RUN_IN} short of the GARDEN end. */
    private Pose sweepStartPose() {
        Pose g = gardenEndPose();
        return POSES.of(g.x() - SWEEP_RUN_IN * Math.cos(g.heading()),
                g.y() - SWEEP_RUN_IN * Math.sin(g.heading()),
                Math.toDegrees(g.heading()));
    }

    /** The park spot, keeping the robot's current heading so the park is a slide, not a turn. */
    private Pose parkKeepingHeading() {
        Pose pk = parkPose();
        return POSES.of(pk.x(), pk.y(), Math.toDegrees(follower.pose().heading()));
    }


    /**
     * One volley: wait for the aim and the wheel, feed, and keep feeding until all 4 have gone or
     * the budget runs out. Then stop the feed whatever happened.
     *
     * <p>Feeder ends a volley at {@code VOLLEY_MAX_MS} (3 s, a static final the auto cannot change)
     * and that clock includes every pause for the wheel or the aim. In ACCURATE mode a 4-ball volley
     * has only about 0.4-0.9 s of slack under it, so one long pause strands a ball, and nothing in
     * Feeder retries. A ball stranded after volley 1 leaves room for only 3 GARDEN balls (G407: 4
     * held), and one stranded after volley 2 blocks a FLOWER ball and costs TIP 2. So when the cap
     * (not the robot) ended the volley short, {@link #volleyOver()} starts it again for the rest,
     * with a fresh 3 s and the same wheel and aim gates. Both cases ran in the closed-loop sim.
     *
     * <p>The race is still the outer limit: {@code waitUntil(aim::isReadyToFire)} has no timeout of
     * its own, so on a camera failure the timer wins and the robot still parks.
     */
    private Command volley(double budgetMs) {
        // Dry run: stand still as long as a real volley takes, so the robot does not leave the
        // instant START is pressed and the Clock reads like a real run's.
        if (DRY_RUN) return waitMs(DRY_RUN_VOLLEY_MS);
        return sequential(
                race(
                        sequential(
                                feeder.resetCountCommand(),
                                waitUntil(aim::isReadyToFire),
                                instant(() -> feeder.startVolley(RobotConstants.Feed.VOLLEY_BALLS)),
                                waitUntil(this::volleyOver)),
                        waitMs(budgetMs)),
                instant(feeder::cancelQueued),   // stops the feed if the timer won mid-volley
                instant(() -> volleys++));
    }

    /**
     * True when the volley is finished. If Feeder's time cap ended it with fewer than 4 counted,
     * fires again for the remainder and returns false.
     *
     * <p>"time limit (3 counted)" can also mean the robot only had 3 aboard (the dip count is the
     * only ball sensor). Then the re-fire feeds an empty robot until Feeder's 1.5 s no-ball test
     * ends it, bounded by the race budget. That only happens when 4 were not aboard anyway.
     */
    private boolean volleyOver() {
        if (feeder.isVolleyActive()) return false;
        int fired = feeder.getShotsFired();   // counted since resetCount() at the volley's start
        if (fired < RobotConstants.Feed.VOLLEY_BALLS && feeder.getLastBurstEnd().contains("time limit")) {
            feeder.startVolley(RobotConstants.Feed.VOLLEY_BALLS - fired);
            return false;
        }
        return true;
    }

    /**
     * Runs the intake ALONE for as long as it is scheduled (the arm going back up). Never finishes
     * by itself -- it is only ever used inside a {@code deadline} or a {@code race}.
     *
     * <p>{@code manualIntake} is ignored while the feeder state machine owns the motor, so this
     * waits for it to be idle first rather than silently doing nothing.
     */
    private Command intakeRunning() {
        if (DRY_RUN) return infinite(() -> { });
        return sequential(
                waitUntil(feeder::isIdle),
                infinite(() -> feeder.manualIntake(Intake.MAIN_POWER)));
    }

    private void intakeOff() {
        if (!DRY_RUN) feeder.manualIntake(0);
    }

    /**
     * COLLECTING: intake on, and the transfer belt at {@link #COLLECT_TRANSFER_POWER} so each
     * ball is carried up and the next one has room (team: the balls "come out before it intakes
     * it all the way" with the belt stopped). The belt only moves while the flywheel is OFF and
     * under {@link #COLLECT_WHEEL_MAX_RPM}: with no kicker, the belt pushes balls straight into the
     * wheel. Call {@link #flywheelOffForCollect()} first. Never finishes by itself.
     */
    private Command collecting() {
        if (DRY_RUN) return infinite(() -> { });
        return sequential(
                waitUntil(feeder::isIdle),
                infinite(() -> {
                    feeder.manualIntake(Intake.MAIN_POWER);
                    boolean belt = !aim.isFlywheelEnabled()
                            && shooter.getCurrentRpm() < COLLECT_WHEEL_MAX_RPM;
                    feeder.manualTransfer(belt ? COLLECT_TRANSFER_POWER : 0);
                    if (belt) beltRan = true;
                    collectText = belt ? "intake + belt ON" : String.format(
                            "intake ON, belt waits for the wheel (%.0f rpm)", shooter.getCurrentRpm());
                }));
    }

    /**
     * End COLLECTING: belt backward {@link #COLLECT_BACKOFF_MS} with the intake still pulling in
     * (top ball off the stopped wheel), then belt off and the flywheel back on.
     *
     * @param keepIntake leave the intake running (the arm is about to go back up)
     */
    private Command stopCollecting(boolean keepIntake) {
        if (DRY_RUN) return instant(() -> { });
        return sequential(
                instant(() -> {
                    feeder.manualIntake(Intake.MAIN_POWER);
                    feeder.manualTransfer(beltRan ? -COLLECT_TRANSFER_POWER : 0);
                    collectText = "belt backing off the wheel";
                }),
                waitMs(COLLECT_BACKOFF_MS),
                instant(() -> collectAllOff(keepIntake)));
    }

    /** Belt off, intake off (unless kept), flywheel back on. Safe to call twice. */
    private void collectAllOff(boolean keepIntake) {
        if (DRY_RUN) return;
        feeder.manualTransfer(0);
        if (!keepIntake) feeder.manualIntake(0);
        beltRan = false;
        collectText = keepIntake ? "intake ON, belt off" : "off";
        flywheelBackOn();
    }

    /** Flywheel off and BRAKED (it stops in about a second instead of coasting), for collecting. */
    private void flywheelOffForCollect() {
        if (DRY_RUN) return;
        shooter.setBrakeWhenStopped(true);
        aim.setFlywheelEnabled(false);
    }

    /** Flywheel back on (coasting mode first: the speed controller needs it). */
    private void flywheelBackOn() {
        if (DRY_RUN) return;
        shooter.setBrakeWhenStopped(false);
        aim.setFlywheelEnabled(true);
    }

    /**
     * Called after every volley that might have tipped the HIVE.
     *
     * <p>Drops the cluster lock so the next camera frame picks the CELL that is actually facing us
     * now. See the class javadoc for why this matters and why the harder pin is opt-in.
     */
    private void afterTip() {
        tips++;
        String was = hiveTracker.getLockedClusterName();
        rememberHive();            // bank the measurement before dropping the estimate
        hiveTracker.resetEstimate();
        if (PIN_OTHER_CELL_AFTER_TIP) {
            BiobuzzTags.Cluster other = otherOurCluster(was);
            if (other != null) hiveTracker.lockCluster(other.shortName);
        }
        recentreSearch();
    }

    /**
     * Keep the last MEASURED field position of the CELL.
     *
     * <p>Called every loop, so by the time anything needs it this is the real thing rather than
     * {@code Hive.NOMINAL_FIELD_X/Y}. {@code resetEstimate()} deliberately does not clear
     * {@code targetFieldX/Y}, but it does clear {@code hasEstimate}, so after a tip this class is
     * the only place the number survives.
     */
    private void rememberHive() {
        if (!hiveTracker.hasTarget()) return;
        hiveX = hiveTracker.getTargetFieldX();
        hiveY = hiveTracker.getTargetFieldY();
        haveHiveFix = true;
    }

    /**
     * Point the search sweep at the HIVE from where the robot is <b>now</b>.
     *
     * <p>This exists because {@code AimController} keeps {@code searchCentreRad} in the
     * <b>robot frame</b> -- it stores {@code turret.getAngleRad()} every loop that the aim is good,
     * so the sweep starts where the HIVE last was <i>relative to the robot</i>. That is exactly
     * right while the robot stays put, and wrong the moment it drives somewhere and turns. Volley 1
     * is fired facing 90 deg from the start; volleys 2 and 3 from the FLOWER, also facing 90 but
     * 120 in further up the field. Without this call,
     * a turret that lost the HIVE during the drive would sweep a 90 deg arc centred on empty field
     * and never recover -- no sighting, no range, no solution, no RPM, and the fire gate never
     * opens. That is the 28-points-versus-8 failure the search was written to prevent, reappearing
     * because the robot moved.
     *
     * <p>Uses the last MEASURED CELL position when there is one, and only falls back to
     * {@code Hive.NOMINAL_FIELD_X/Y} -- which that constant's own javadoc flags as copied from a
     * comment rather than measured -- before the first sighting of the match.
     */
    private void recentreSearch() {
        Pose p = follower.pose();
        double tx = haveHiveFix ? hiveX : RobotConstants.Hive.NOMINAL_FIELD_X;
        double ty = haveHiveFix ? hiveY : RobotConstants.Hive.NOMINAL_FIELD_Y;

        // Via the turret so the field -> robot conversion and the nearest-whole-turn choice are
        // the SAME code init uses, rather than a second hand-rolled copy that could disagree about
        // which way round the travel to go. AimController overwrites targetAngleRad on any loop it
        // has a target, so setting it here only has an effect while the HIVE is actually lost --
        // which is the only time it is wanted.
        turret.setTargetFieldAngleRad(Math.atan2(ty - p.y(), tx - p.x()), p.heading());
        aim.setSearchCentreRad(Math.toRadians(turret.getTargetAngleDeg()));
    }

    /**
     * Our alliance's other CELL -- the one that comes up when {@code lockedName} goes down.
     *
     * <p>Returns null if the name is unknown or the alliance somehow has only one cluster, in which
     * case the caller pins nothing and vision re-chooses on merit. Null is the safe answer here:
     * pinning a guess is worse than not pinning.
     */
    private BiobuzzTags.Cluster otherOurCluster(String lockedName) {
        if (lockedName == null) return null;
        for (BiobuzzTags.Cluster c : BiobuzzTags.Cluster.values()) {
            if (c.alliance == alliance() && !c.shortName.equalsIgnoreCase(lockedName)) return c;
        }
        return null;
    }

    // ==============================================================================================
    // Driving
    // ==============================================================================================

    /**
     * Drive to {@code to}, with a timeout and a real settle test.
     *
     * <p>{@code lazy()} is what makes the {@code from} pose honest. Built eagerly, every path in the
     * routine would start from where the robot was <i>planned</i> to be; built here, each starts
     * from {@code follower.pose()} -- where it actually is after the drift of the phase before.
     * The old version hard-coded {@code drive(startPose(), clearPose())}, which was only ever right
     * on the first path.
     *
     * <p>The timeout is lazy for the same reason: {@code waitMs} captures its argument when it is
     * constructed, so a live clock reading has to be taken inside the supplier.
     */
    private Command driveTo(Supplier<Pose> to) {
        return driveTo(to, false);
    }

    /**
     * Drive to a pose and hold it.
     *
     * <p>Built when the leg STARTS (lazy), so the path begins where the robot actually is and the
     * timeout reads the live clock. Ends with hold(...) whether the drive finished or timed out:
     * Ivy's follow() does nothing when it is cancelled, so without the hold a timed-out path keeps
     * driving on every follower.update() (verified, Ivy 1.1.1 PedroCommands bytecode).
     *
     * @param settle also wait (up to {@link #SETTLE_MAX_MS}) until the robot is really within
     *               1 in and 3 deg of the target. Needed before shooting or collecting: isBusy() is
     *               NOT a settle test, it drops about 100 ms after the path ends whether or not the
     *               robot has arrived (Foresight#calculateHold timeout, pedro-core 3.0.1).
     */
    private Command driveTo(Supplier<Pose> to, boolean settle) {
        return driveTo(to, settle, null, 1.0);
    }

    /**
     * {@link #driveTo(Supplier, boolean)} along a curve.
     *
     * @param via        Bezier control points between here and the target; null = straight line
     * @param turnDoneAt the turn to the target heading is finished by this fraction of the path
     */
    private Command driveTo(Supplier<Pose> to, boolean settle, Supplier<Pose[]> via,
                            double turnDoneAt) {
        return driveAlong(to, settle,
                (from, target) -> route(from, via == null ? null : via.get(), target, turnDoneAt),
                0);
    }

    /**
     * {@link #driveTo(Supplier, boolean, Supplier, double)} along any path {@code build} makes
     * from (where the robot is, the target).
     *
     * @param stuckGraceMs the "stuck far from the end" test cannot fire before this: for a path
     *                     that starts by moving across (the GARDEN path rises off the wall first),
     *                     where the distance to the end hardly shrinks at first
     */
    private Command driveAlong(Supplier<Pose> to, boolean settle,
                               BiFunction<Pose, Pose, Path> build, double stuckGraceMs) {
        return lazy(() -> {
            final Pose target = to.get();
            final Pose from = follower.pose();
            Command finish = settle
                    ? race(waitUntil(() -> arrived(target)), waitMs(SETTLE_MAX_MS))
                    : instant(() -> { });
            if (Math.hypot(target.x() - from.x(), target.y() - from.y()) < 0.5) {
                // Already there. Pedro's Line throws on a zero-length path; a hold does the job.
                return sequential(instant(() -> holdAt(target)), finish);
            }
            holding = null;   // following a path now, not holding anything
            final Path path = build.apply(from, target);
            final BooleanSupplier stuck = stuckFar(target, stuckGraceMs);
            final int[] stopped = {0};   // 1 = still just short of the end, 2 = stuck far from it
            return sequential(
                    race(
                            sequential(
                                    follow(follower, path).requiring(follower),
                                    waitUntil(() -> !follower.isBusy())),
                            // Still, just short of the end (a wall, the FLOWER): done.
                            waitUntil(() -> {
                                if (!stalledNear(target)) return false;
                                stopped[0] = 1;
                                return true;
                            }),
                            // Getting no closer, far from the end: something is in the way.
                            waitUntil(() -> {
                                if (!stuck.getAsBoolean()) return false;
                                stopped[0] = 2;
                                return true;
                            }),
                            // Never drive past the end of the match.
                            waitMs(legBudgetMs(from, target))),
                    // Stopped by something: hold where it IS, facing the right way. Holding the
                    // target would keep driving into whatever stopped it -- the dented wall.
                    instant(() -> {
                        if (stopped[0] == 2) pushStops++;
                        holdAt(stopped[0] != 0 ? hereFacing(target) : holdPoint(target));
                    }),
                    finish);
        });
    }

    /**
     * How long one leg may run before it is cut off: {@link #DRIVE_BUDGET_MS}, or longer for a long
     * leg, and never past the end of the match.
     *
     * <p>A flat 4.5 s cut the 127 in GARDEN-to-FLOWER leg off about 20 in short in the closed-loop
     * sim (real TipAuto + real Pedro follower, robot at 40 in/s): the robot then held where it was,
     * shot from there and ran the flower intake at nothing. A leg that arrives early still ends
     * early (isBusy), so a longer budget only costs time when the robot is blocked.
     */
    private double legBudgetMs(Pose from, Pose to) {
        double inches = Math.hypot(to.x() - from.x(), to.y() - from.y());
        double want = Math.max(DRIVE_BUDGET_MS, 1500 + DRIVE_MS_PER_IN * inches);
        return Math.max(250, Math.min(want, remainingMs() - 250));
    }

    /** Where the robot is now, with the target's heading. */
    private Pose hereFacing(Pose target) {
        Pose p = follower.pose();
        return POSES.of(p.x(), p.y(), Math.toDegrees(target.heading()));
    }

    /** The path for one leg: a straight line, or a Bezier curve through {@code via}. */
    private Path route(Pose from, Pose[] via, Pose to, double turnDoneAt) {
        if (via == null || via.length == 0) return straight(from, to);
        Pose[] pts = new Pose[via.length + 2];
        pts[0] = from;
        System.arraycopy(via, 0, pts, 1, via.length);
        pts[pts.length - 1] = to;
        // linear(a, b, t): turn from a to b over the first t of the path, then hold b
        // (pedro-core 3.0.1 Path.linear(Pose, Pose, double) -> piecewise interpolator).
        return turnDoneAt < 1.0
                ? curve(pts).linear(from, to, turnDoneAt)
                : curve(pts).linear(from, to);
    }

    /**
     * A fresh "stuck" test for one leg: true once the robot is more than
     * {@link #HOLD_TARGET_WITHIN_IN} from {@code target} and has not got {@link #PUSH_STILL_IN}
     * closer to it for {@link #PUSH_GIVE_UP_MS}.
     *
     * <p>Without it a robot stopped by something far from the end of a leg -- a corner caught on
     * the HIVE frame, another robot, odometry several percent short at the FLOWER -- drove into it
     * at path power for the whole leg budget, up to 7 s (review, 2026-12-18). Progress, not
     * stillness, so rocking on slipping wheels still counts as stuck. Every leg in this auto gets
     * closer to its target the whole way (the FLOWER curve was chosen so it does), so a robot that
     * is driving normally never trips it.
     */
    private BooleanSupplier stuckFar(Pose target, double graceMs) {
        final double[] best = {Double.MAX_VALUE};
        final long[] bestNano = {0};
        final long startNano = System.nanoTime();
        return () -> {
            Pose p = follower.pose();
            double d = Math.hypot(target.x() - p.x(), target.y() - p.y());
            long now = System.nanoTime();
            if (d < best[0] - PUSH_STILL_IN) {
                best[0] = d;
                bestNano[0] = now;
                return false;
            }
            if ((now - startNano) / 1e6 < graceMs) return false;
            return d > HOLD_TARGET_WITHIN_IN && (now - bestNano[0]) / 1e6 >= PUSH_GIVE_UP_MS;
        };
    }

    /** Every hold goes through here, so stopPushing() knows what is being held. */
    private void holdAt(Pose p) {
        follower.hold(p);
        holding = p;
    }

    /**
     * Once a loop: never keep pushing on something. If the robot is holding a point more than
     * {@link #PUSH_GIVE_UP_IN} away and its position has not changed by {@link #PUSH_STILL_IN}
     * for {@link #PUSH_GIVE_UP_MS}, the point is unreachable -- hold where the robot is.
     *
     * <p>Position only, not heading: a robot shoving a wall can twist back and forth on slipping
     * wheels, but it does not travel. A robot that overshot and is being pulled back IS
     * travelling, so it is left alone. Only the hold point changes, so a robot that was not
     * moving anyway stays exactly where it is; one that is pushing stops pushing.
     */
    private void stopPushing() {
        Pose p = follower.pose();
        long now = System.nanoTime();
        if (stillRef == null || Math.hypot(p.x() - stillRef.x(), p.y() - stillRef.y()) > PUSH_STILL_IN) {
            stillRef = p;
            stillSinceNano = now;
        }
        if (holding == null) return;
        double d = Math.hypot(holding.x() - p.x(), holding.y() - p.y());
        if (d > PUSH_GIVE_UP_IN && (now - stillSinceNano) / 1e6 >= PUSH_GIVE_UP_MS) {
            holdAt(hereFacing(holding));
            if (d > PUSH_REPORT_IN) pushStops++;   // shorter than that is friction, not a wall
        }
    }

    /** Still for {@link #STALL_MS} and within {@link #HOLD_TARGET_WITHIN_IN} of {@code target}. */
    private boolean stalledNear(Pose target) {
        Pose p = follower.pose();
        return (System.nanoTime() - lastMoveNano) / 1e6 >= STALL_MS
                && Math.hypot(target.x() - p.x(), target.y() - p.y()) <= HOLD_TARGET_WITHIN_IN;
    }

    /**
     * Records when the robot last moved: more than 0.25 in or 0.5 deg from where it last was. Once
     * a loop, straight after follower.update().
     */
    private void trackMotion() {
        Pose p = follower.pose();
        if (lastSeenPose == null
                || Math.hypot(p.x() - lastSeenPose.x(), p.y() - lastSeenPose.y()) > 0.25
                || Math.abs(Math.IEEEremainder(p.heading() - lastSeenPose.heading(), 2 * Math.PI))
                        > Math.toRadians(0.5)) {
            lastSeenPose = p;
            lastMoveNano = System.nanoTime();
        }
    }

    /** Within 1 in and 3 deg of {@code target}. */
    private boolean arrived(Pose target) {
        Pose p = follower.pose();
        double headingErrDeg = Math.toDegrees(
                Math.abs(Math.IEEEremainder(target.heading() - p.heading(), 2 * Math.PI)));
        return headingErrDeg < 3.0 && Math.hypot(target.x() - p.x(), target.y() - p.y()) < 1.0;
    }

    /**
     * An intermediate waypoint: drive to it and hand straight over to the next leg, with no settle
     * and no hold. Each settle costs about 0.4 s and three of them pushed the park past 30 s. Safe
     * because the next leg's follow() replaces this path immediately, so nothing is left chasing a
     * dead one. Only ever used directly before another leg.
     */
    private Command passThrough(Supplier<Pose> to) {
        return lazy(() -> {
            final Pose target = to.get();
            final Pose from = follower.pose();
            if (Math.hypot(target.x() - from.x(), target.y() - from.y()) < 0.5) {
                return instant(() -> { });   // already there; a zero-length Line would throw
            }
            holding = null;   // following a path now, not holding anything
            final BooleanSupplier stuck = stuckFar(target, 0);
            final boolean[] gaveUp = {false};
            return sequential(
                    race(
                            follow(follower, straight(from, target)).requiring(follower),
                            // Getting no closer: stop shoving and go on to the next leg, which
                            // starts from wherever the robot is.
                            waitUntil(() -> {
                                if (!stuck.getAsBoolean()) return false;
                                gaveUp[0] = true;
                                return true;
                            }),
                            waitMs(legBudgetMs(from, target))),
                    instant(() -> { if (gaveUp[0]) pushStops++; }));
        });
    }

    /**
     * What to hold at the end of a drive: the TARGET if the robot got within
     * {@link #HOLD_TARGET_WITHIN_IN} (finish the last inch and the last few degrees while
     * shooting), otherwise where it IS (it is stuck on something; holding the target would keep
     * shoving it).
     */
    private Pose holdPoint(Pose target) {
        Pose p = follower.pose();
        return Math.hypot(target.x() - p.x(), target.y() - p.y()) <= HOLD_TARGET_WITHIN_IN
                ? target : p;
    }

    /**
     * A straight path between two poses, turning from {@code from}'s heading to {@code to}'s the
     * short way round, evenly along the leg.
     *
     * <p>THIS WAS {@code linear(to, from)}, and that was the "turns left, turns back, does nothing"
     * bug. In pedro-core 3.0.1 {@code linear(a, b)} commands heading {@code a} at the start of the
     * path and {@code b} at the end, for line() exactly as for curve() (Interpolator#linear,
     * Curve#pathCompletion; checked against the jar with a test harness, 2026-12-18). So the swap
     * snapped to the target heading at once, then unwound back to the START heading by the end of
     * the leg, and every leg that turned finished facing where it began. The team README's note
     * that Pedro 3 reverses line() headings does not match this jar. It never showed in the old
     * autos because none of their legs changed heading.
     */
    private Path straight(Pose from, Pose to) {
        return line(from, to).linear(from, to);
    }

    private void parkEverything() {
        feeder.stopTransfer();
        feeder.cancelQueued();
        feeder.manualIntake(0);
        aim.setAimingEnabled(false);
        shooter.setBrakeWhenStopped(false);
        shooter.idle();
        turret.stop();
        flower.stow();
    }

    // ==============================================================================================
    // Loop
    // ==============================================================================================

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
        if (USE_FLOWER) flower.stow();   // STOW at START too; it only leaves STOW at the FLOWER
        schedule(routine());
    }

    @Override
    public void loop() {
        // Fixed order, once each. Odometry first because everything below reads a pose; vision
        // before aim because aim consumes the target estimate; feeder last so a shot requested
        // this loop is acted on next loop rather than inside the same one.
        follower.update();
        trackMotion();
        stopPushing();
        odometry.update();
        ballSorter.update();
        hiveTracker.update(odometry, turret.getAngleRad(), turret.getRateRadPerSec());
        aim.update();
        feeder.update();
        rememberHive();
        Scheduler.execute();

        telemetry.addData("Step", step + (DRY_RUN ? "   (DRY RUN)" : ""));
        telemetry.addData("Clock", "%.1f s   %.1f s left", elapsedSec(), remainingMs() / 1000.0);
        telemetry.addData("Volleys", "%d fired   %s", volleys,
                skipped.isEmpty() ? "nothing skipped" : "SKIPPED " + skipped);
        if (pushStops > 0) {
            telemetry.addData("BLOCKED", "%d x -- stopped pushing and held where it was", pushStops);
        }
        telemetry.addData("Shooting", feeder.isRapidFiring() ? "FIRING ALL BALLS"
                : feeder.getLastBurstEnd());
        telemetry.addLine();
        telemetry.addData("Aim", aim.getReadinessText());
        telemetry.addData("Turret", turret.getStatusText());
        telemetry.addData("Flywheel", "%.0f / %.0f rpm",
                shooter.getCurrentRpm(), shooter.getTargetRpm());
        telemetry.addData("Collect", "%s   arm %s", collectText, flower.status());
        telemetry.addData("CELL", "%s   %d%%",
                hiveTracker.getLockedClusterName() == null
                        ? "re-acquiring" : hiveTracker.getLockedClusterName(),
                hiveTracker.getLastPercentFound());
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
        if (savedWaitForRecovery != null) RobotConstants.Feed.WAIT_FOR_RECOVERY = savedWaitForRecovery;
        parkEverything();
        if (hiveTracker != null) hiveTracker.close();
    }
}
