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
import org.firstinspires.ftc.teamcode.subsystems.Flower;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.PedroOdometry;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.Ballistics;
import org.firstinspires.ftc.teamcode.util.BallType;
import org.firstinspires.ftc.teamcode.vision.HiveTracker;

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
 * TWO-TIP AUTO: preloads tip the starting CELL, then GARDEN + FLOWER POLLEN tip the far CELL.
 *
 * <h2>The plan (team's Pedro visualizer path, 2026-12-13)</h2>
 * <pre>
 *   START (56.5, 10.5)   shoot the 4 preloads into the CELL facing up      -> TIP 1 (3 NECTAR + 4)
 *   path1 (56, 36)       drive off the wall, turn to 180
 *   GARDEN (11.5, 10.7)  flower STOWED, intake ON (transfer OFF): 4 POLLEN
 *   SHOOT (56.8, 129.2)  shoot them into the far CELL, now facing up (needs 8 to tip)
 *   lineup (46.6, 116.7) line up square to the far-wall FLOWER
 *   FLOWER (46.9, 128.1) flower DOWN (INTAKE), intake ON: 4 POLLEN, flower back to STOW
 *   SHOOT (57.6, 129.3)  shoot them into the far CELL: 4 + 4 = 8          -> TIP 2
 *   PARK (10.6, 107.0)   in the LOADING ZONE
 * </pre>
 * Paths 2-7 are reverse-tangent: the robot drives BACKWARD, so the intake and flower (on the back)
 * lead into the GARDEN and the FLOWER.
 *
 * <h2>Why the preloads are shot from START, not from path1's end</h2>
 * The team asked for the preloads first. START is also the better spot: the camera points up at
 * 42.5 deg and sees about +/-21 deg, so from START (45 in from the CELL) the tags are near the middle
 * of the picture, while at path1's end (20 in) they are at the very top edge. And path1's end is
 * under the tipping HIVE (G409: do not catch what it drops). Set {@link #DRIVE_THROUGH_PATH1} false
 * to skip it and drive straight to the GARDEN.
 *
 * <h2>Rules this obeys</h2>
 * G407: never more than 4 balls aboard -- every pickup is shot before the next. G402: every point is
 * on our half. If time runs short, whatever is happening stops and the robot parks
 * ({@link #PARK_RESERVE_MS}), so PARK (5) is never lost to a slow step.
 */
public abstract class TwoTipAuto extends OpMode {

    // ==============================================================================================
    // The path, RED, exactly as exported from the visualizer. Blue = rotated 180 deg (see pose()).
    // {x, y, heading deg}
    // ==============================================================================================
    static final double[] START   = {56.539, 10.5156, 90};
    static final double[] P1      = {56, 36, 180};
    static final double[] GARDEN  = {11.5081, 10.6803, 29.6436};
    static final double[] SHOOT_1 = {56.7877, 129.198, -110.9093};
    static final double[] LINEUP  = {46.5598, 116.6791, 50.7512};
    static final double[] FLOWER  = {46.8926, 128.0969, -91.67};
    static final double[] SHOOT_2 = {57.5687, 129.3398, -173.3596};
    static final double[] PARK    = {10.6315, 106.9715, 25.4806};

    /**
     * RED CELL aim points, from team 12303's CAD-derived field map (+/-1 in). Used ONLY to point the
     * turret's search the right way; the camera does the real aiming.
     */
    static final double[] CELL_START = {59.26, 55.50};   // faces up at the start
    static final double[] CELL_FAR   = {59.26, 88.48};   // faces up after the first tip

    // ==============================================================================================
    // Settings
    // ==============================================================================================
    /** false = skip path1 and drive from START straight to the GARDEN. */
    public static boolean DRIVE_THROUGH_PATH1 = true;
    /** Each ball waits for the flywheel to recover (ACCURATE). FAST sent balls 1-2 long. */
    public static boolean ACCURATE_BURST = true;

    public static double GARDEN_INTAKE_MS = 1200;    // intake time at the GARDEN
    public static double FLOWER_DROP_MS   = 400;     // flower servo: STOW -> INTAKE
    public static double FLOWER_INTAKE_MS = 1500;    // intake time at the FLOWER
    public static double FLOWER_RAISE_MS  = 300;     // flower back up before driving away
    /** Intake power while carrying balls to the shooting spot (keeps them in, does not stall hard). */
    public static double CARRY_POWER      = 0.30;

    public static double PRELOAD_SHOT_BUDGET_MS = 6000;
    public static double SHOT_BUDGET_MS         = 5000;
    /** When this little is left, stop and park. */
    public static double PARK_RESERVE_MS        = 4000;

    // ==============================================================================================
    // Per alliance
    // ==============================================================================================
    protected abstract RobotConstants.Alliance alliance();

    private boolean blue() { return alliance() == RobotConstants.Alliance.BLUE; }

    /** RED: the CELL facing up at the start is RED AUDIENCE; BLUE: BLUE SCORING. */
    private String startCell() { return blue() ? "BLUE SCORING" : "RED AUDIENCE"; }
    private String farCell()   { return blue() ? "BLUE AUDIENCE" : "RED SCORING"; }

    protected static final PoseFactory POSES = PoseFactory.degrees();

    /** A red {x, y, deg} as a pose for this alliance. Blue is the red path rotated about the centre. */
    private Pose pose(double[] p) {
        return blue() ? POSES.of(144 - p[0], 144 - p[1], p[2] + 180) : POSES.of(p[0], p[1], p[2]);
    }

    private double[] xy(double[] p) { return blue() ? new double[]{144 - p[0], 144 - p[1]} : p; }

    // ==============================================================================================

    private Follower follower;
    private PedroOdometry odometry;
    private HiveTracker hiveTracker;
    private Turret turret;
    private Shooter shooter;
    private BallSorter ballSorter;
    private Feeder feeder;
    private AimController aim;
    private Flower flower;

    private String step = "init";
    private final StringBuilder shots = new StringBuilder();
    private long startNano;
    private boolean started, parking, volleyStarted;
    private boolean savedWaitForRecovery;
    private double intakePower = 0;

    private double elapsedSec() { return started ? (System.nanoTime() - startNano) / 1e9 : 0; }

    private double remainingMs() { return 30000 - elapsedSec() * 1000.0; }

    private boolean timeToPark() { return started && remainingMs() < PARK_RESERVE_MS; }

    private Command label(String name) { return instant(() -> step = name); }

    // ==============================================================================================
    // Init
    // ==============================================================================================

    @Override
    public void init() {
        Scheduler.reset();
        RobotConstants.alliance = alliance();
        savedWaitForRecovery = RobotConstants.Feed.WAIT_FOR_RECOVERY;
        RobotConstants.Feed.WAIT_FOR_RECOVERY = ACCURATE_BURST;

        follower = PedroConstants.createFollower(hardwareMap);
        follower.setPose(pose(START));
        follower.update();
        // PedroOdometry, never Odometry: Odometry's constructor zeroes the Pinpoint (see TipAuto).
        odometry = new PedroOdometry(hardwareMap, follower);

        hiveTracker = new HiveTracker(hardwareMap);
        turret = new Turret(hardwareMap);
        shooter = new Shooter(hardwareMap);
        ballSorter = new BallSorter(hardwareMap);
        feeder = new Feeder(hardwareMap, shooter);
        aim = new AimController(odometry, hiveTracker, turret, shooter, ballSorter);
        feeder.setAimGate(aim::isAimedForShot);
        flower = new Flower(hardwareMap);           // does not move until START

        // No position sensor: the turret MUST be pointing straight forward at INIT.
        turret.zeroHere();
        turret.enable();
        hiveTracker.setManualExposure();
        hiveTracker.setPreferredCluster(startCell());

        // Pre-aim at the starting CELL so vision finds it at once; the flywheel spins up during
        // INIT as soon as it is seen (the RPM needs the range).
        Pose s = pose(START);
        double[] c = xy(CELL_START);
        turret.setTargetFieldAngleRad(Math.atan2(c[1] - s.y(), c[0] - s.x()), s.heading());
        aim.setSearchCentreRad(Math.toRadians(turret.getTargetAngleDeg()));
        aim.setAssumedBall(BallType.POLLEN);       // preloads, GARDEN and FLOWER are all POLLEN
        aim.setAimingEnabled(true);
        aim.setFlywheelEnabled(true);

        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
    }

    @Override
    public void init_loop() {
        follower.update();
        odometry.update();
        ballSorter.update();
        hiveTracker.update(odometry, turret.getAngleRad(), turret.getRateRadPerSec());
        aim.update();
        feeder.update();

        telemetry.addLine("2-TIP AUTO -- " + alliance());
        telemetry.addLine("Before START, check all five:");
        telemetry.addData(" 1 turret straight forward", turret.getStatusText());
        telemetry.addData(" 2 4 POLLEN loaded", "front ball just short of the flywheel");
        telemetry.addData(" 3 flower folded up (STOW)", flower.status());
        telemetry.addData(" 4 HIVE seen", hiveTracker.hasTarget()
                ? String.format("YES  %s  %.0f in", hiveTracker.getLastClusterName(), hiveTracker.getLastRange())
                : aim.isSearching() ? "searching... turret is sweeping" : "NO -- nothing fires until seen");
        telemetry.addData(" 5 flywheel", shooter.getTargetRpm() > 0
                ? String.format("%.0f / %.0f rpm  %s", shooter.getCurrentRpm(), shooter.getTargetRpm(),
                        shooter.isAtSpeed() ? "READY" : "spinning up")
                : "waits for the HIVE to be seen");
        telemetry.addLine();
        telemetry.addData("Aim", aim.getReadinessText());
        telemetry.addData("Burst", RobotConstants.Feed.WAIT_FOR_RECOVERY ? "ACCURATE" : "FAST");
        telemetry.addData("Path1", DRIVE_THROUGH_PATH1 ? "yes (via 56,36)" : "skipped (straight to GARDEN)");
        String fault = shooter.getFaultText();
        if (fault != null) telemetry.addLine("!! " + fault);
        telemetry.update();
    }

    // ==============================================================================================
    // The routine
    // ==============================================================================================

    private Command routine() {
        return sequential(
                label("1 shoot 4 preloads (TIP 1)"),
                shoot("preloads", PRELOAD_SHOT_BUDGET_MS, CELL_START),
                // After tip 1 the far CELL faces up: aim there from now on.
                instant(() -> hiveTracker.setPreferredCluster(farCell())),

                guard(sequential(
                        label("2 to the GARDEN"),
                        instant(() -> {
                            aim.setFlywheelEnabled(false);
                            flower.stow();
                            setIntake(Intake.MAIN_POWER);     // intake only, transfer stays off
                        }),
                        DRIVE_THROUGH_PATH1 ? driveTo(P1, Heading.LINEAR, false) : instant(() -> { }),
                        driveTo(GARDEN, Heading.BACKWARD, false),
                        label("3 GARDEN intake"),
                        waitMs(GARDEN_INTAKE_MS),
                        instant(() -> setIntake(CARRY_POWER)))),

                guard(sequential(
                        label("4 to the shooting spot"),
                        instant(() -> aim.setFlywheelEnabled(true)),   // spins up on the way
                        driveTo(SHOOT_1, Heading.BACKWARD, true),
                        label("5 shoot GARDEN balls"),
                        shoot("garden", SHOT_BUDGET_MS, CELL_FAR))),

                guard(sequential(
                        label("6 line up with the FLOWER"),
                        // Flywheel stays ON here: the FLOWER stop is ~4 s, and keeping it at speed
                        // saves a spin-up before the last volley, when time is tightest.
                        driveTo(LINEUP, Heading.BACKWARD, false),
                        driveTo(FLOWER, Heading.BACKWARD, false),
                        label("7 FLOWER intake"),
                        instant(() -> flower.intake()),
                        waitMs(FLOWER_DROP_MS),
                        instant(() -> setIntake(Intake.MAIN_POWER)),
                        waitMs(FLOWER_INTAKE_MS),
                        instant(() -> { flower.stow(); setIntake(CARRY_POWER); }),
                        waitMs(FLOWER_RAISE_MS))),

                guard(sequential(
                        label("8 to the shooting spot"),
                        instant(() -> aim.setFlywheelEnabled(true)),
                        driveTo(SHOOT_2, Heading.BACKWARD, true),
                        label("9 shoot FLOWER balls (TIP 2)"),
                        shoot("flower", SHOT_BUDGET_MS, CELL_FAR))),

                label("10 PARK"),
                instant(() -> {
                    parking = true;
                    feeder.cancelQueued();
                    aim.setFlywheelEnabled(false);
                    flower.stow();
                    setIntake(0);
                }),
                driveTo(PARK, Heading.BACKWARD, true),
                label("DONE"),
                instant(this::parkEverything));
    }

    /** Skip this step if it is time to park, and cut it short if that time arrives mid-step. */
    private Command guard(Command c) {
        return c.until(this::timeToPark).unless(this::timeToPark);
    }

    private enum Heading { LINEAR, BACKWARD }

    /**
     * Drive from wherever the robot IS to a path point. Built when the step starts, so a step that
     * was cut short does not leave the next path starting from the wrong place.
     *
     * @param settle wait until Pedro says the robot has stopped (for shooting and parking)
     */
    private Command driveTo(double[] target, Heading heading, boolean settle) {
        return lazy(() -> {
            Pose from = follower.pose();
            Pose to = pose(target);
            // Pedro 3 line(): linear() arguments SWAPPED on purpose (team README / BasicCompAuto).
            Path path = heading == Heading.LINEAR
                    ? line(from, to).linear(to, from)
                    : line(from, to).reverseTangent();
            double lengthIn = Math.hypot(to.x() - from.x(), to.y() - from.y());
            double budgetMs = 1500 + 45 * lengthIn;    // a wedged path can't eat the auto
            Command f = follow(follower, path).requiring(follower);
            Command body = settle ? sequential(f, waitUntil(() -> !follower.isBusy())) : f;
            return race(body, waitMs(budgetMs));
        });
    }

    /** Intake off, flywheel on, wait for READY, fire the volley, give up after budgetMs. */
    private Command shoot(String what, double budgetMs, double[] cell) {
        return sequential(
                instant(() -> {
                    volleyStarted = false;
                    setIntake(0);
                    aim.setFlywheelEnabled(true);
                    // Point the search where the CELL should be from here (vision takes over).
                    Pose p = follower.pose();
                    double[] c = xy(cell);
                    aim.setSearchCentreRad(Ballistics.wrapRad(
                            Math.atan2(c[1] - p.y(), c[0] - p.x()) - p.heading()));
                }),
                race(
                        sequential(
                                waitUntil(aim::isReadyToFire),
                                instant(() -> {
                                    volleyStarted = true;
                                    feeder.startVolley(RobotConstants.Feed.VOLLEY_BALLS);
                                }),
                                waitUntil(() -> !feeder.isVolleyActive())),
                        waitMs(budgetMs)),
                instant(() -> {
                    feeder.cancelQueued();
                    if (shots.length() > 0) shots.append(", ");
                    shots.append(what).append(' ')
                         .append(volleyStarted ? feeder.getVolleyBalls() + " fired" : "NOT FIRED (never READY)");
                }));
    }

    private void setIntake(double power) {
        intakePower = power;
        feeder.manualIntake(power);
    }

    private void parkEverything() {
        feeder.cancelQueued();
        feeder.manualIntake(0);
        feeder.manualTransfer(0);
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
        flower.stow();
        schedule(routine());
    }

    @Override
    public void loop() {
        follower.update();
        odometry.update();
        ballSorter.update();
        hiveTracker.update(odometry, turret.getAngleRad(), turret.getRateRadPerSec());
        aim.update();
        feeder.update();
        Scheduler.execute();

        telemetry.addData("Step", step + (parking ? "" : timeToPark() ? "  (out of time -> park)" : ""));
        telemetry.addData("Clock", "%.1f s   %.1f s left", elapsedSec(), remainingMs() / 1000.0);
        telemetry.addData("Shots", shots.length() == 0 ? "-" : shots.toString());
        telemetry.addData("Shooting", feeder.isRapidFiring() ? "FIRING" : feeder.getLastBurstEnd());
        telemetry.addData("Intake", feeder.isRapidFiring() ? "(feeding)" : String.format("%.0f%%", intakePower * 100));
        telemetry.addData("Flower", flower.status());
        telemetry.addLine();
        telemetry.addData("Aim", aim.getReadinessText());
        telemetry.addData("Target", hiveTracker.hasTarget()
                ? String.format("%s  %.0f in", hiveTracker.getLockedClusterName(), hiveTracker.getLastRange())
                : "none");
        telemetry.addData("Flywheel", "%.0f / %.0f rpm", shooter.getCurrentRpm(), shooter.getTargetRpm());
        telemetry.addData("Pose", "%.1f, %.1f @ %.0f deg",
                follower.pose().x(), follower.pose().y(), Math.toDegrees(follower.pose().heading()));
        String fault = shooter.getFaultText();
        if (fault != null) telemetry.addLine("!! " + fault);
        telemetry.update();
    }

    @Override
    public void stop() {
        RobotConstants.Feed.WAIT_FOR_RECOVERY = savedWaitForRecovery;
        if (feeder != null) parkEverything();
        if (hiveTracker != null) {
            hiveTracker.setPreferredCluster(null);
            hiveTracker.close();
        }
    }
}
