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
import org.firstinspires.ftc.teamcode.vision.HiveTracker;

import java.util.List;

/**
 * T26 -- MOVING SHOT TUNER: shoot while driving, and tune the one number the moving-shot
 * correction hangs on, {@code RobotConstants.Shoot.RELEASE_LATENCY_SEC}.
 *
 * <h2>Gamepad 1 (one person does everything)</h2>
 * <pre>
 *   Sticks          drive, FULL speed (this test needs real speed)
 *   R2 (tap)        SHOOT ONE ball (waits for READY)   L2 + R2   shoot now, no aim check
 *   R1 (click)      intake on/off                      L1 hold   intake + transfer backward
 *   Cross           auto-aim + flywheel on/off         L3        LEAD on/off (the correction)
 *   D-pad up/down   LATENCY +/- 0.01 s
 *   D-pad left      mark that shot: went LEFT          D-pad right  mark: went RIGHT
 *   Circle          mark that shot: GOOD               Square       UNDO the last mark
 *   Triangle        forget the CELL, look again (after the HIVE tips)
 *   Touchpad        next page (DRIVE / TALLY / PASTE)
 *   START           pin / unpin the CELL
 *   Share           clear every tally and put LATENCY back to the committed value
 * </pre>
 * In INIT only, Circle = RED and Square = BLUE, as in T22 and T23.
 *
 * <h2>Why this test exists</h2>
 * A ball leaving a moving robot keeps the robot's velocity, so the aim has to be displaced by
 * {@code -robotVelocity * flightTime} ({@link Ballistics} does that), and the flight time is
 * offset by {@code RELEASE_LATENCY_SEC} -- the gap between the feed gate opening and the ball
 * actually leaving the wheel. If that number is wrong the shot misses to one side WHILE MOVING
 * and the miss REVERSES when you drive the other way. That reversal is the whole signal:
 * <ul>
 *   <li>crossing LEFT and missing LEFT, crossing RIGHT and missing RIGHT -- the correction is
 *       too small, the ball is still carrying the robot's motion: MORE latency.</li>
 *   <li>crossing LEFT and missing RIGHT, crossing RIGHT and missing LEFT -- over-corrected:
 *       LESS latency.</li>
 *   <li>missing the SAME side both ways -- not the lead at all. That is a fixed aim bias, and
 *       it belongs in T23 (D-pad LEFT/RIGHT there, then SAVE). Fix that first or this test
 *       reads it as a lead error.</li>
 * </ul>
 *
 * <h2>Two things it does differently from T22, deliberately</h2>
 * ONE ball per press, not a four-ball volley: a volley spreads over most of a second, during
 * which the robot drives somewhere else, so balls 2-4 cannot be attributed to the speed and
 * direction that the screen showed. One ball, one known speed, one mark.
 * <p>The aim is NOT locked during the shot. T22 freezes it so all four balls in a burst leave on
 * one line; here the lead must stay live right up to the moment the ball leaves, which is the
 * thing being measured.
 *
 * <h2>Why LATENCY is applied as an aim trim and not written to the constant</h2>
 * {@code RELEASE_LATENCY_SEC} is {@code public static final} (RobotConstants.java:514), so an
 * OpMode cannot assign it -- unlike the KV/KP/TOLERANCE values T22 edits, which are not final.
 * So this tuner holds its own value and feeds the DIFFERENCE to {@link AimController} as an aim
 * trim, scaled from the solver's own lead:
 * <pre>
 *   leadAngleRad = -(sideways speed) * flightTime / distance      (what Ballistics applied)
 *   extra trim   =  leadAngleRad * (extra latency / flightTime)   (= the same term for the extra)
 * </pre>
 * That is exactly the aim the real constant would have produced, to first order, and it is zero
 * when standing still, so it cannot disturb a standing shot or the T23 offset table (which
 * AimController adds separately). What it does NOT reproduce is the few RPM that the same change
 * makes to the virtual distance. Paste the number into RobotConstants when you are happy and the
 * real constant does both.
 *
 * <h2>Both CELLs</h2>
 * The HIVE has two CELLs and after a tip the scoring one is the other cluster, so nothing here
 * assumes the right-hand CELL: START pins whichever one you are shooting at so it cannot swap
 * mid-test, and Triangle forgets it when the HIVE tips. START, not L1 -- L1 is held to reverse
 * the intake, and when the pin lived on L1 in T22 every jam-clearing press silently pinned the
 * tracker to the dead CELL.
 */
@TeleOp(name = "T26 Moving Shot Tuner (shoot on the move)", group = "Test")
public class T26_MovingShotTuner extends OpMode {

    /** One ball per press. See the javadoc: a volley cannot be attributed to one speed. */
    private static final int BALLS_PER_SHOT = 1;
    private static final double LATENCY_STEP_SEC = 0.01;
    /** Below this the shot counts as a standing shot, in/s. */
    private static final double STILL_IN_S = 4.0;
    /** Sideways speed below which there is no lateral lead worth judging, in/s. */
    private static final double CROSS_MIN_IN_S = 6.0;

    private static final int LEFT = 0, GOOD = 1, RIGHT = 2;
    private static final int STRAIGHT = 0, CROSS_L = 1, CROSS_R = 2;
    private static final String[] PAGES = {"DRIVE", "TALLY", "PASTE"};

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
    private int page = 0;
    private String note = "";
    private final boolean[] rt = new boolean[1];

    /** What this OpMode is pretending RELEASE_LATENCY_SEC is. */
    private double latencySec = RobotConstants.Shoot.RELEASE_LATENCY_SEC;

    /** [direction bucket][LEFT/GOOD/RIGHT] */
    private final int[][] tally = new int[3][3];
    private int lastBucket = -1, lastResult = -1;

    // The shot in the air, waiting to be marked.
    private boolean prevFeeding, havePending;
    private double pendSpeed, pendCross, pendLeadDeg, pendLatency, pendDist;
    private int pendBucket;
    private int dropped;

    // This loop's motion relative to the CELL.
    private double speedIn, closeIn, crossIn;
    private int bucket;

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
        telemetry.addLine("T26 MOVING SHOT TUNER");
        telemetry.addLine(String.format(">>> ALLIANCE: %s <<<   (CIRCLE = RED, SQUARE = BLUE)",
                RobotConstants.alliance));
        telemetry.addLine("Turret STRAIGHT FORWARD, robot still, then START.");
        telemetry.addLine("Then: drive SIDEWAYS past the CELL and shoot one ball at a time.");
        telemetry.addData("ODOM", odometry.getStatusText());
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

        geometry();
        buttons();

        // FULL speed, unlike T22/T23's half: a lead error only shows up at match pace.
        drive.driveRobotCentric(
                MecanumDrive.shapeStick(-gamepad1.left_stick_y),
                MecanumDrive.shapeStick(-gamepad1.left_stick_x),
                MecanumDrive.shapeStick(-gamepad1.right_stick_x));

        aim.setAimTrimRad(latencyTrimRad());
        aim.setAimingEnabled(aimOn);
        aim.update();

        if (shotPending && aim.isReadyToFire()) {
            shotPending = false;
            feeder.startVolley(BALLS_PER_SHOT);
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

        capture();
        screen();
        prev.copy(gamepad1);
    }

    private static boolean click(float trigger, boolean[] held) {
        if (!held[0] && trigger > 0.5) { held[0] = true; return true; }
        if (held[0] && trigger < 0.2) held[0] = false;
        return false;
    }

    /**
     * How we are moving with respect to the CELL. The lateral miss is driven by the SIDEWAYS
     * component only -- closing and opening move the required RPM, not the aim -- so the tally
     * buckets on that.
     */
    private void geometry() {
        speedIn = odometry.getSpeed();
        double dx = hiveTracker.getTargetFieldX() - odometry.getX();
        double dy = hiveTracker.getTargetFieldY() - odometry.getY();
        double d = Math.hypot(dx, dy);
        if (!hiveTracker.hasTarget() || d < 1e-6) {
            closeIn = 0; crossIn = 0; bucket = STRAIGHT; return;
        }
        double ux = dx / d, uy = dy / d;
        double vx = odometry.getFieldVelX(), vy = odometry.getFieldVelY();
        closeIn = vx * ux + vy * uy;            // + = closing on the CELL
        crossIn = ux * vy - uy * vx;            // + = crossing to the LEFT of the shooting line
        bucket = crossIn > CROSS_MIN_IN_S ? CROSS_L
               : crossIn < -CROSS_MIN_IN_S ? CROSS_R : STRAIGHT;
    }

    /** The extra lead that this screen's LATENCY asks for, over the committed constant. */
    private double latencyTrimRad() {
        double extra = latencySec - RobotConstants.Shoot.RELEASE_LATENCY_SEC;
        Ballistics.Solution s = aim.getSolution();
        if (!aim.isLeadEnabled() || extra == 0 || !s.valid || s.flightTimeSec < 0.05) return 0;
        return s.leadAngleRad * (extra / s.flightTimeSec);
    }

    private void buttons() {
        if (gamepad1.a && !prev.a) {
            aimOn = !aimOn;
            if (!aimOn) { shotPending = false; feeder.cancelQueued(); }
        }
        if (gamepad1.right_bumper && !prev.right_bumper) intakeOn = !intakeOn;
        if (gamepad1.left_stick_button && !prev.left_stick_button) {
            aim.setLeadEnabled(!aim.isLeadEnabled());
            note = aim.isLeadEnabled() ? "LEAD ON -- the correction is in"
                                       : "LEAD OFF -- aims straight at it, misses with the motion";
        }

        if (click(gamepad1.right_trigger, rt)) {
            if (!aimOn) note = "Aim is OFF -- press CROSS";
            else if (shotPending || feeder.isVolleyActive()) {
                shotPending = false; feeder.cancelQueued(); note = "Shot cancelled";
            } else if (gamepad1.left_trigger > 0.5) {
                feeder.startVolley(BALLS_PER_SHOT, false); note = "FORCED shot";
            } else { shotPending = true; note = ""; }
        }

        if (gamepad1.dpad_up && !prev.dpad_up) setLatency(latencySec + LATENCY_STEP_SEC);
        if (gamepad1.dpad_down && !prev.dpad_down) setLatency(latencySec - LATENCY_STEP_SEC);

        if (gamepad1.dpad_left && !prev.dpad_left) mark(LEFT);
        if (gamepad1.dpad_right && !prev.dpad_right) mark(RIGHT);
        if (gamepad1.b && !prev.b) mark(GOOD);
        if (gamepad1.x && !prev.x) undo();

        if (gamepad1.y && !prev.y) {
            hiveTracker.resetEstimate();
            note = "CELL forgotten -- looking again (use this after a tip)";
        }

        // START = pin / unpin the CELL, so the two CELLs cannot swap mid-test. NOT L1: that is
        // held to reverse the intake a few lines above, and T22 learned the hard way that a pin
        // on L1 means every jam-clearing press pins the tracker, after which it rejects every
        // other cluster and reads "NO CELL" while pointed straight at a good one.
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

        if (gamepad1.back && !prev.back) {
            for (int b = 0; b < 3; b++) for (int r = 0; r < 3; r++) tally[b][r] = 0;
            lastBucket = -1;
            havePending = false;
            dropped = 0;
            latencySec = RobotConstants.Shoot.RELEASE_LATENCY_SEC;
            note = String.format("Cleared. LATENCY back to %.2f s", latencySec);
        }
    }

    private void setLatency(double sec) {
        // -0.40, not 0: RELEASE_LATENCY_SEC ships at 0.10, so a floor of 0 leaves only two
        // D-pad DOWN presses of travel. The lead is built on a 78 deg flight time while the
        // hood is physically 62, so "lead too BIG" is the likely field verdict and the knob
        // must be able to get there instead of bottoming out and repeating itself forever.
        latencySec = Math.max(-0.40, Math.min(0.40, sec));
        note = String.format("LATENCY %.2f s (%+.2f) -- mark a few shots BOTH ways before judging",
                latencySec, latencySec - RobotConstants.Shoot.RELEASE_LATENCY_SEC);
    }

    /**
     * Latch the shot the instant the feed gate opens -- which is the exact event
     * RELEASE_LATENCY_SEC is measured from, and the last moment the aim was free to change.
     * {@code volleyFeeding} is set once per volley (Feeder.java:374), so this fires once a shot.
     */
    private void capture() {
        boolean feeding = feeder.isVolleyFeeding();
        if (feeding && !prevFeeding) {
            if (havePending) dropped++;            // fired again before marking the last one
            Ballistics.Solution s = aim.getSolution();
            havePending = true;
            pendSpeed = speedIn;
            pendCross = crossIn;
            pendBucket = bucket;
            pendLeadDeg = Math.toDegrees(s.leadAngleRad + latencyTrimRad());
            pendLatency = latencySec;
            pendDist = s.tableDistanceIn > 0 ? s.tableDistanceIn : hiveTracker.getLastRange();
            gamepad1.rumble(120);
            note = String.format("ball away: %s, sideways %+.0f in/s -- mark it",
                    head(pendBucket), pendCross);
        }
        prevFeeding = feeding;
    }

    private void mark(int result) {
        if (!havePending) { note = "nothing to mark -- shoot one first (R2)"; return; }
        tally[pendBucket][result]++;
        lastBucket = pendBucket;
        lastResult = result;
        havePending = false;
        note = String.format("%s: %.0f in/s %s, lead %+.1f deg, latency %.2f s, %.0f in",
                result == GOOD ? "GOOD" : result == LEFT ? "went LEFT" : "went RIGHT",
                pendSpeed, head(pendBucket), pendLeadDeg, pendLatency, pendDist);
    }

    private void undo() {
        if (lastBucket < 0) { note = "nothing to undo"; return; }
        tally[lastBucket][lastResult]--;
        havePending = true;   // markable again -- mark() cleared this, and the documented
                              // recovery from a mis-tap is undo then mark the right one.
        note = "last mark taken back off " + head(lastBucket);
        lastBucket = -1;
    }

    private static String head(int b) {
        return b == CROSS_L ? "driving LEFT" : b == CROSS_R ? "driving RIGHT" : "straight at it";
    }

    private String dirWord() {
        if (speedIn < STILL_IN_S) return "STILL";
        String along = closeIn > 0 ? "CLOSING" : "OPENING";
        if (crossIn > CROSS_MIN_IN_S) return "CROSSING LEFT + " + along;
        if (crossIn < -CROSS_MIN_IN_S) return "CROSSING RIGHT + " + along;
        return along;
    }

    /** One line per direction, with what that direction's misses mean for the lead. */
    private String bucketLine(int b) {
        int l = tally[b][LEFT], g = tally[b][GOOD], r = tally[b][RIGHT];
        int n = l + g + r;
        if (n == 0) return String.format("%-14s --", head(b));
        String says = "";
        if (b == CROSS_L) says = l > r ? "-> lead too SMALL" : r > l ? "-> lead too BIG" : "";
        if (b == CROSS_R) says = r > l ? "-> lead too SMALL" : l > r ? "-> lead too BIG" : "";
        return String.format("%-14s %d shots  %dL %dG %dR  %s", head(b), n, l, g, r, says);
    }

    /**
     * Under-corrected means the ball still carries the robot's motion: crossing LEFT it lands
     * LEFT, crossing RIGHT it lands RIGHT. Over-corrected is the mirror of that. Misses that do
     * NOT swap sides when you swap direction are not a lead error at all.
     */
    private String verdict() {
        int under = tally[CROSS_L][LEFT] + tally[CROSS_R][RIGHT];
        int over  = tally[CROSS_L][RIGHT] + tally[CROSS_R][LEFT];
        int good  = tally[CROSS_L][GOOD] + tally[CROSS_R][GOOD];
        int shots = under + over + good;
        int nL = tally[CROSS_L][LEFT] + tally[CROSS_L][GOOD] + tally[CROSS_L][RIGHT];
        int nR = tally[CROSS_R][LEFT] + tally[CROSS_R][GOOD] + tally[CROSS_R][RIGHT];
        // BOTH ways, not 4 total. The whole test is whether the miss REVERSES when you drive
        // the other way; four shots all one way cannot show that, and gating on the total
        // would hand back a confident verdict from half the evidence.
        if (nL < 2 || nR < 2) {
            return String.format("need 2 each way -- have %d crossing LEFT, %d crossing RIGHT",
                    nL, nR);
        }
        if (shots < 4) return "need more moving shots -- at least 2 each way";
        if (under >= over + 2) return "LEAD TOO SMALL -> D-pad UP";
        if (over >= under + 2) return "LEAD TOO BIG -> D-pad DOWN";
        if (under + over >= 3) return "misses do NOT reverse -> not the lead, it is the aim (T23)";
        return String.format("LOOKS RIGHT at %.2f s -- touchpad to PASTE", latencySec);
    }

    private void screen() {
        Ballistics.Solution s = aim.getSolution();

        if (!odometry.isHealthy()) {
            telemetry.addLine("!!! ODOM " + odometry.getStatusText() + " -- NUMBERS BELOW ARE WRONG");
        }

        String status;
        if (!aimOn) status = "AIM OFF -- press CROSS";
        else if (feeder.isVolleyFeeding()) status = ">>> BALL GOING <<<";
        else if (aim.isReadyToFire()) status = shotPending ? "FIRING..." : "##### READY -- R2 #####";
        else if (!hiveTracker.hasTarget()) status = "NO CELL -- point the robot at it";
        else if (aim.isFlipping()) status = "turret going the long way round...";
        else status = (shotPending ? "R2 waiting: " : "") + aim.getReadinessText();
        telemetry.addLine(status);
        telemetry.addLine(String.format("[%s]   touchpad = next page", PAGES[page]));

        if (page == 0) {
            telemetry.addLine();
            telemetry.addData("SPEED  ", "%.0f in/s   %s", speedIn, dirWord());
            telemetry.addData("       ", "sideways %+.0f   toward %+.0f", crossIn, closeIn);
            telemetry.addData("LEAD   ", "%+.1f deg  (%s)   %s",
                    Math.toDegrees(s.leadAngleRad + latencyTrimRad()),
                    s.leadAngleRad + latencyTrimRad() >= 0 ? "aims LEFT" : "aims RIGHT",
                    aim.isLeadEnabled() ? "" : "<< LEAD IS OFF (L3)");
            telemetry.addData("DIST   ", "%.0f in, aiming at %.0f  (%+.0f in)",
                    s.actualDistanceIn, s.virtualDistanceIn,
                    s.virtualDistanceIn - s.actualDistanceIn);
            telemetry.addData("LATENCY", "%.2f s  (up/down %.2f)", latencySec, LATENCY_STEP_SEC);
            telemetry.addLine();
            telemetry.addLine("mark it:  LEFT <-   CIRCLE = GOOD   -> RIGHT   (SQUARE undo)");
            // The buckets are computed from the robot's own velocity, so LEFT/RIGHT mean the
            // ROBOT's left and right. Stand beside the crossing path instead of behind it and
            // your left can be its right, which mirrors every mark and makes a real reversal
            // read as a clean result.
            telemetry.addLine("LEFT/RIGHT = seen FROM BEHIND THE ROBOT, looking at the CELL");
        } else if (page == 1) {
            telemetry.addLine(bucketLine(CROSS_L));
            telemetry.addLine(bucketLine(CROSS_R));
            telemetry.addLine(bucketLine(STRAIGHT));
            telemetry.addLine();
            telemetry.addLine(">>> " + verdict());
            telemetry.addData("LATENCY", "%.2f s   waiting to mark: %s   lost: %d",
                    latencySec, havePending ? "1" : "0", dropped);
        } else {
            telemetry.addLine("PHOTOGRAPH THIS PAGE");
            telemetry.addLine(String.format("paste: RELEASE_LATENCY_SEC = %.3f;   (was %.3f)",
                    latencySec, RobotConstants.Shoot.RELEASE_LATENCY_SEC));
            telemetry.addLine();
            telemetry.addLine(String.format("LEFT  %dL %dG %dR | RIGHT %dL %dG %dR | STRAIGHT %dL %dG %dR",
                    tally[CROSS_L][LEFT], tally[CROSS_L][GOOD], tally[CROSS_L][RIGHT],
                    tally[CROSS_R][LEFT], tally[CROSS_R][GOOD], tally[CROSS_R][RIGHT],
                    tally[STRAIGHT][LEFT], tally[STRAIGHT][GOOD], tally[STRAIGHT][RIGHT]));
            telemetry.addLine(verdict());
            telemetry.addData("aim offset", "%+.1f deg from the T23 table at this distance",
                    aim.getTableOffsetDeg());
            telemetry.addData("CELL   ", "%s   (START = pin/unpin, TRIANGLE = forget)",
                    hiveTracker.getPinnedClusterName() != null
                            ? "PINNED " + hiveTracker.getPinnedClusterName()
                            : (hiveTracker.getLockedClusterName() == null ? "--"
                                    : hiveTracker.getLockedClusterName() + " (free)"));
            telemetry.addData("health ", "odom %s | cam %.0f fps | tags %d%%",
                    odometry.getStatusText(), hiveTracker.getVisionPortal().getFps(),
                    hiveTracker.getLastPercentFound());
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
