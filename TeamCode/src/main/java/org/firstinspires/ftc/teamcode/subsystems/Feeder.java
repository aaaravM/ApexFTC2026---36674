package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.RobotConstants;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitUntil;

/**
 * Puts <b>one ball at a time</b> into the flywheel, and counts them.
 *
 * <h2>Why one at a time matters more than it sounds</h2>
 * Every feed path in this repo before now was "hold a button, run the transfer at full power".
 * That is fine for testing and useless for scoring, for two separate reasons:
 *
 * <ol>
 *   <li><b>The autonomous needs an exact count.</b> The HIVE tips at 3 POLLEN on top of the 3
 *       NECTAR the field is set up with, and a robot starts with exactly 4 POLLEN. Firing "for
 *       about a second" either wastes the spare or throws two balls at a flywheel that has only
 *       recovered for one.</li>
 *   <li><b>A ball fed while the wheel is recovering gets the wrong speed.</b> Each shot pulls the
 *       flywheel down, and {@link Shooter#isAtSpeed()} deliberately requires it to have settled
 *       again. Continuous feed overruns that gate by design -- the second and third balls leave at
 *       whatever speed the wheel happened to be passing through.</li>
 * </ol>
 *
 * <p>So this class exposes a request, not a power: {@link #requestShot()} queues exactly one ball
 * and {@link #getShotsFired()} says how many have actually gone. The caller decides <i>when</i> by
 * checking its own readiness gate; this class only owns the mechanism.
 *
 * <h2>Two ways to put a ball in, chosen by what is fitted</h2>
 * <ul>
 *   <li><b>Belt pulse (the robot today).</b> There is no kicker: the transfer belt carries balls
 *       straight into the flywheel, and its BRAKE holds them back when stopped. One shot is one
 *       burst of belt travel, {@link RobotConstants.Feed#FEED_PULSE_MS} long, tuned with T17 so it
 *       moves exactly one ball in. The belt is otherwise stopped, so {@link #runTransfer()} does
 *       nothing in this mode: running it continuously would stream every ball into the wheel and
 *       bypass the aim gate entirely.</li>
 *   <li><b>Kicker.</b> If a servo named "kicker" is in the robot configuration, it pushes each
 *       ball and the belt only stages the next one.</li>
 * </ul>
 * The 2026-12-07 robot configuration has no "kicker", and the team confirmed none is fitted.
 *
 * <h2>The state machine</h2>
 * <pre>
 *   IDLE --requestShot()--&gt; KICKING --(pulse / KICK_MS)--&gt; RETURNING --(RETURN_MS)--&gt; IDLE
 * </pre>
 * KICKING is the belt burst in belt mode. Non-blocking: {@link #update()} advances it from the
 * OpMode loop. Nothing here sleeps, because a sleep in an FTC loop also stops odometry, vision and
 * the turret.
 */
public class Feeder {

    /** RAPID = intake + transfer on continuously, for as long as rapid fire is held. */
    private enum State { IDLE, KICKING, RETURNING, RAPID }

    /** Null when no kicker is configured; the belt then feeds by itself. */
    private final Servo kicker;
    private final DcMotorEx transfer;
    /** "intakemain". Runs with the transfer on every belt shot, as the team's feedOn() does. */
    private final DcMotorEx intake;
    /** Optional. When set, a belt burst ends the moment the flywheel dips (ball went through). */
    private final Shooter shooter;

    private State state = State.IDLE;
    private long stateEnteredNano;
    private int queued;
    private int shotsFired;
    private boolean transferRunning;
    private String lastBurstEnd = "-";
    private boolean rapidRequested;
    private boolean dipArmed = true;
    private boolean volleyActive;
    private boolean volleyFeeding;
    private int volleyTarget;
    private long volleyFeedStartNano;
    private long volleyLastShotNano = -1;
    private boolean rapidIsVolley;

    // ---- One ball at a time, at full speed (volley gate) ----
    /** Optional "aim is good" check from AimController; null = do not check the aim. */
    private java.util.function.BooleanSupplier aimGate;
    private boolean volleyCheckAim = true;
    private boolean feedPaused;
    private long pausedSinceNano;
    private long lastGateNano;
    /** True while the belt + intake are actually running in RAPID (a volley can pause them). */
    private boolean feedOn;
    private double openFeedMs;
    private int volleyStartCount;
    private int waitsForWheel, waitsForAim;
    private String waitReason = "";

    // Start as the committed constants. Only T17 changes them, so it can fire through this real
    // state machine with positions that have not been written into RobotConstants yet.
    private double homePos = RobotConstants.Feed.KICKER_HOME;
    private double kickPos = RobotConstants.Feed.KICKER_KICK;
    private double kickMs = RobotConstants.Feed.KICK_MS;
    private double pulseMs = RobotConstants.Feed.FEED_PULSE_MS;

    public Feeder(HardwareMap hardwareMap) { this(hardwareMap, null); }

    /**
     * @param shooter if given, each belt burst stops as soon as the flywheel RPM dips by
     *                {@link RobotConstants.Feed#DIP_RPM}, instead of always running the full
     *                {@link RobotConstants.Feed#FEED_PULSE_MS}.
     */
    public Feeder(HardwareMap hardwareMap, Shooter shooter) {
        this.shooter = shooter;
        // tryGet, not get: with no kicker configured, get() threw at INIT and took T17 and
        // TIP AUTO down with it.
        kicker = hardwareMap.tryGet(Servo.class, RobotConstants.Names.KICKER);

        // The team's working code (Shoot4Auto feedOn, 2026-12-07) feeds with the transfer AND the
        // intake on together: the transfer alone does not move the balls.
        intake = hardwareMap.tryGet(DcMotorEx.class, RobotConstants.Names.INTAKE);
        if (intake != null) {
            intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            // Found on the robot 2026-12-07 in T17: forward power ran the intake AWAY from the
            // transfer, so it fought the belt and pushed balls back. REVERSE_INTAKE fixes that.
            intake.setDirection(RobotConstants.Feed.REVERSE_INTAKE
                    ? DcMotorSimple.Direction.REVERSE
                    : DcMotorSimple.Direction.FORWARD);
            intake.setPower(0);
        }

        // NOTE: "transfer" is a DcMotorEx on this robot, not a CRServo. TeleOpMain used to fetch it
        // as CRServo and threw at init the moment it was enabled; TeleOpBasic, T7 and T13 all fetch
        // it as DcMotorEx, which is what the config actually contains.
        transfer = hardwareMap.get(DcMotorEx.class, RobotConstants.Names.FEEDER);
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        if (kicker != null) kicker.setPosition(homePos);
        transfer.setPower(0);
    }

    /** True if a kicker servo is configured; false means the belt feeds by itself. */
    public boolean hasKicker() { return kicker != null; }

    /** The state machine is mid-shot and owns the belt (belt mode) or the kicker. */
    private boolean busy() { return state != State.IDLE; }

    // ==============================================================================================
    // Transfer belt
    // ==============================================================================================

    /**
     * Kicker mode: run the transfer, which walks balls up to the kicker.
     *
     * <p>Belt mode: <b>does nothing</b>. With no kicker the belt is the only thing holding balls
     * away from the flywheel, so running it continuously would fire every ball at once,
     * regardless of whether the flywheel or aim is ready. Shots move the belt by themselves.
     */
    public void runTransfer() {
        if (kicker == null) return;
        transfer.setPower(RobotConstants.Feed.TRANSFER_POWER);
        transferRunning = true;
    }

    /** Run the belt backwards, to clear a jam. Ignored mid-shot in belt mode. */
    public void reverseTransfer() {
        if (kicker == null && busy()) return;
        transfer.setPower(-RobotConstants.Feed.TRANSFER_POWER);
        transferRunning = true;
    }

    /** Stop the belt. Ignored mid-shot in belt mode, so it cannot cut a feed burst short. */
    public void stopTransfer() {
        if (kicker == null && busy()) return;
        transfer.setPower(0);
        transferRunning = false;
    }

    /**
     * Drive the belt by hand at {@code power} (positive = toward the flywheel), for loading and
     * test OpModes. Ignored while a shot is in progress, so it cannot fight the state machine.
     */
    public void manualTransfer(double power) {
        if (busy()) return;
        transfer.setPower(power);
        transferRunning = power != 0;
    }

    /**
     * Hand loading: transfer at full power and the intake with it, both the same way.
     * {@code direction} +1 = toward the flywheel, -1 = backward, 0 = stop. Ignored mid-shot.
     */
    public void manualFeed(int direction) {
        if (busy()) return;
        int d = Integer.signum(direction);
        setFeed(d * RobotConstants.Feed.TRANSFER_POWER, d * Intake.MAIN_POWER);
    }

    private void setFeed(double transferPower, double intakePower) {
        transfer.setPower(transferPower);
        if (intake != null) intake.setPower(intakePower);
        transferRunning = transferPower != 0;
    }

    /** True if the intake motor was found, so feeding runs both stages. */
    public boolean hasIntake() { return intake != null; }

    /** How the last belt burst ended: "flywheel dip", "time limit", or "-" before the first. */
    public String getLastBurstEnd() { return lastBurstEnd; }

    public boolean isTransferRunning() { return transferRunning; }

    // ==============================================================================================
    // Tuning overrides (T17 only -- matches and the auto use the RobotConstants values)
    // ==============================================================================================

    /** Use these kicker positions instead of the committed ones. Takes effect on the next move. */
    public void setKickerPositions(double home, double kick) {
        homePos = home;
        kickPos = kick;
    }

    /** Use this kick duration instead of {@link RobotConstants.Feed#KICK_MS}. */
    public void setKickMs(double ms) { kickMs = Math.max(0, ms); }

    public double getKickMs() { return kickMs; }

    /** Use this belt burst length instead of {@link RobotConstants.Feed#FEED_PULSE_MS}. */
    public void setPulseMs(double ms) { pulseMs = Math.max(0, ms); }

    public double getPulseMs() { return pulseMs; }

    // ==============================================================================================
    // Shots
    // ==============================================================================================

    /**
     * Rapid fire: while {@code on}, the intake and transfer run continuously at full power and
     * every ball goes straight into the flywheel, as the team's Shoot4Auto feeds. Each flywheel
     * dip is counted as one shot. Call every loop with the button state; false stops the feed.
     * Belt mode only.
     */
    public void setRapidFire(boolean on) { rapidRequested = on && kicker == null; }

    /** True while the intake + transfer are feeding continuously (hold or volley). */
    public boolean isRapidFiring() { return state == State.RAPID; }

    /**
     * One-click volley: wait until the flywheel is READY, then run intake + transfer continuously
     * until {@code balls} flywheel dips have been counted (plus {@link RobotConstants.Feed#AFTER_LAST_MS}
     * so the last one clears), or {@link RobotConstants.Feed#VOLLEY_MAX_MS} has passed. This is the
     * team's Shoot4Auto sequence. Belt mode only; needs the Shooter passed to the constructor.
     */
    public void startVolley(int balls) { startVolley(balls, true); }

    /**
     * @param checkAim false = ignore the aim gate (a forced shot); the wheel-speed gate still
     *                 applies so every ball leaves at the right speed.
     */
    public void startVolley(int balls, boolean checkAim) {
        if (kicker != null || balls <= 0) return;
        volleyActive = true;
        volleyFeeding = false;
        volleyTarget = shotsFired + balls;
        volleyStartCount = shotsFired;
        volleyLastShotNano = -1;
        volleyCheckAim = checkAim;
        // Stamped here too, so the "never reached speed" timeout below has a start even if
        // volleyFeeding never becomes true.
        volleyFeedStartNano = System.nanoTime();
        feedPaused = false;
        openFeedMs = 0;
        waitsForWheel = 0;
        waitsForAim = 0;
        waitReason = "";
    }

    /**
     * Between balls in a volley, also wait for this to be true (e.g. "turret on target"). Without
     * it only the flywheel speed is checked.
     */
    public void setAimGate(java.util.function.BooleanSupplier gate) { aimGate = gate; }

    /** What the volley is waiting for right now ("wheel +95 rpm", "aim"), or "" if feeding. */
    public String getWaitReason() { return volleyActive && feedPaused ? waitReason : ""; }

    /** Balls fired so far in the current (or last) volley. */
    public int getVolleyBalls() { return shotsFired - volleyStartCount; }

    /**
     * The volley gate: feed only while the wheel is at speed (and the aim is good). Returns true
     * when the belt may run this loop. Pauses hold the next ball with the belt's BRAKE.
     */
    private boolean volleyGateOpen(long now) {
        boolean aimOk = !volleyCheckAim || aimGate == null || aimGate.getAsBoolean();
        double off = 0;
        boolean wheelGated = RobotConstants.Feed.WAIT_FOR_RECOVERY
                && shooter != null && shooter.getTargetRpm() > 0;
        if (wheelGated) off = shooter.getTargetRpm() - shooter.getCurrentRpm();

        if (feedPaused) {
            boolean wheelOk = !wheelGated || Math.abs(off) < RobotConstants.Feed.RESUME_RPM
                    || (now - pausedSinceNano) / 1e6 >= RobotConstants.Feed.RECOVER_MAX_MS;
            if (wheelOk && aimOk) feedPaused = false;
            else waitReason = !aimOk ? "aim" : String.format("wheel %+.0f rpm", off);
        } else {
            boolean wheelBad = wheelGated && Math.abs(off) > RobotConstants.Feed.PAUSE_RPM;
            if (wheelBad || !aimOk) {
                feedPaused = true;
                pausedSinceNano = now;
                openFeedMs = 0;   // something hit the wheel (or the aim moved): not empty
                if (wheelBad) waitsForWheel++; else waitsForAim++;
                waitReason = wheelBad ? String.format("wheel %+.0f rpm", off) : "aim";
            }
        }
        return !feedPaused;
    }

    public boolean isVolleyActive() { return volleyActive; }

    /** True once the volley is feeding (it waits for READY first). */
    public boolean isVolleyFeeding() { return volleyActive && volleyFeeding; }

    private void endVolley(String why) {
        volleyActive = false;
        volleyFeeding = false;
        lastBurstEnd = why;
    }

    /** Intake alone, by hand: + = in, - = out. Ignored while feeding for a shot. */
    public void manualIntake(double power) {
        if (busy() || intake == null) return;
        intake.setPower(power);
    }

    /** Queue exactly one ball. Safe to call repeatedly; each call adds one. */
    public void requestShot() { queued++; }

    /** Queue {@code n} balls. */
    public void requestShots(int n) { if (n > 0) queued += n; }

    /** Abandon anything not yet fired, and park the kicker (or stop the belt). */
    public void cancelQueued() {
        queued = 0;
        rapidRequested = false;
        if (volleyActive) endVolley("stopped");
        if (state != State.IDLE) {
            if (kicker != null) {
                kicker.setPosition(homePos);
            } else {
                setFeed(0, 0);
            }
            feedOn = false;
            state = State.RETURNING;
            stateEnteredNano = System.nanoTime();
        }
    }

    public int getShotsFired() { return shotsFired; }

    public int getQueued() { return queued; }

    public void resetCount() { shotsFired = 0; }

    /** True when the kicker is home (or the belt burst is over) and nothing is waiting to fire. */
    public boolean isIdle() { return state == State.IDLE && queued == 0 && !volleyActive; }

    /** Advance the state machine. Call once per loop. */
    public void update() {
        long now = System.nanoTime();

        // ---- Continuous feeding (hold or volley) takes over AT ONCE, from any state. ----
        // No waiting for a single-shot burst or RETURN_MS to finish: that wait is what made the
        // third ball late in the first rapid-fire test (2026-12-07).
        // GIVE UP if the wheel never gets there. Without this a volley armed through the
        // forced-shot path (L2+R2, which skips the aim gate but not the speed gate) stays active
        // forever on a wheel that cannot reach speed -- and an active volley forces the driver's
        // belt power to zero.
        if (volleyActive && !volleyFeeding
                && (now - volleyFeedStartNano) / 1e6 >= RobotConstants.Feed.VOLLEY_MAX_MS) {
            endVolley("never reached speed");
        }
        if (volleyActive && !volleyFeeding
                && (shooter == null || shooter.getTargetRpm() <= 0 || shooter.isAtSpeed())) {
            volleyFeeding = true;
            volleyFeedStartNano = now;
        }
        boolean wantFeed = kicker == null && (rapidRequested || (volleyActive && volleyFeeding));
        if (wantFeed) {
            rapidIsVolley = volleyActive && !rapidRequested;
            if (state != State.RAPID) {
                queued = 0;
                setFeed(RobotConstants.Feed.TRANSFER_POWER, Intake.MAIN_POWER);
                feedOn = true;
                dipArmed = true;
                dipPeak = Double.NaN;
                state = State.RAPID;
                stateEnteredNano = now;
                lastGateNano = now;
                openFeedMs = 0;
            }
            int before = shotsFired;
            countDip();
            if (shotsFired != before) {
                openFeedMs = 0;   // a ball went through: not empty

                // STOP THE BELT THE INSTANT A BALL IS COUNTED. This is what fixes "2 then 2".
                //
                // volleyGateOpen() below only pauses once the FILTERED rpm has fallen more than
                // PAUSE_RPM under target. The filter lags ~40 ms, the dip takes time to develop,
                // and the belt runs at full power the whole while -- so by the time the gate
                // notices, the next ball is already in the wheel. Two balls leave, then the gate
                // finally closes, then two more.
                //
                // Reacting faster cannot fix that; the belt has to stop BEFORE the next ball
                // arrives. Counting the ball is the earliest possible signal we have, so the
                // pause is taken here rather than waiting for a threshold. The existing resume
                // logic (back within RESUME_RPM, or RECOVER_MAX_MS) still decides when to go on.
                if (RobotConstants.Feed.WAIT_FOR_RECOVERY && volleyActive && !rapidRequested) {
                    feedPaused = true;
                    pausedSinceNano = now;
                    waitsForWheel++;
                    waitReason = "wheel recovering";
                    setFeed(0, 0);
                    feedOn = false;
                }
            }
            if (volleyActive && !rapidRequested) {
                if (shotsFired >= volleyTarget && volleyLastShotNano < 0) volleyLastShotNano = now;

                // One ball at a time: run the belt only while the wheel is at speed and the aim
                // is good. After the last counted ball it just runs, so that ball clears.
                boolean open = volleyLastShotNano >= 0 || volleyGateOpen(now);
                double dtMs = (now - lastGateNano) / 1e6;
                lastGateNano = now;
                if (open) openFeedMs += dtMs;
                if (open != feedOn) {
                    if (open) setFeed(RobotConstants.Feed.TRANSFER_POWER, Intake.MAIN_POWER);
                    else      setFeed(0, 0);   // BRAKE holds the next ball
                    feedOn = open;
                }

                double secs = (now - volleyFeedStartNano) / 1e9;
                String waits = waitsForWheel + waitsForAim == 0 ? ""
                        : String.format(", waited: wheel %dx aim %dx", waitsForWheel, waitsForAim);
                if (volleyLastShotNano >= 0
                        && (now - volleyLastShotNano) / 1e6 >= RobotConstants.Feed.AFTER_LAST_MS) {
                    endVolley(String.format("volley: all %d balls in %.1f s%s",
                            getVolleyBalls(), secs, waits));
                } else if (openFeedMs >= RobotConstants.Feed.NO_BALL_MS) {
                    endVolley(String.format("volley: %d balls in %.1f s, then empty%s",
                            getVolleyBalls(), secs, waits));
                } else if (secs * 1000 >= RobotConstants.Feed.VOLLEY_MAX_MS) {
                    endVolley(String.format("volley: time limit %.1f s (%d counted%s)",
                            RobotConstants.Feed.VOLLEY_MAX_MS / 1000, getVolleyBalls(), waits));
                }
            } else if (!feedOn) {
                setFeed(RobotConstants.Feed.TRANSFER_POWER, Intake.MAIN_POWER);
                feedOn = true;
            }
            if (rapidRequested || volleyActive) return;
        }
        if (state == State.RAPID) {
            // Feeding just ended. Stop immediately; BRAKE holds whatever is left.
            setFeed(0, 0);
            feedOn = false;
            // A volley wrote its own reason in endVolley(); a hold did not.
            if (!rapidIsVolley) {
                lastBurstEnd = String.format("held RT for %.1f s", (now - stateEnteredNano) / 1e9);
            }
            state = State.IDLE;
            stateEnteredNano = now;
            return;
        }

        double elapsedMs = (now - stateEnteredNano) / 1e6;

        switch (state) {
            case IDLE:
                if (queued > 0) {
                    queued--;
                    if (kicker != null) {
                        kicker.setPosition(kickPos);
                    } else {
                        // Belt mode: the burst IS the shot. Transfer + intake, as feedOn().
                        setFeed(RobotConstants.Feed.TRANSFER_POWER, Intake.MAIN_POWER);
                    }
                    state = State.KICKING;
                    stateEnteredNano = System.nanoTime();
                }
                break;

            case KICKING: {
                boolean done;
                if (kicker != null) {
                    done = elapsedMs >= kickMs;
                } else if (flywheelDipped()) {
                    done = true;
                    lastBurstEnd = String.format("flywheel dip after %.0f ms", elapsedMs);
                } else {
                    done = elapsedMs >= pulseMs;
                    if (done) lastBurstEnd = String.format("time limit %.0f ms (no dip seen)", pulseMs);
                }
                if (done) {
                    if (kicker != null) {
                        kicker.setPosition(homePos);
                    } else {
                        // BRAKE holds the next ball back while the flywheel recovers.
                        setFeed(0, 0);
                    }
                    state = State.RETURNING;
                    stateEnteredNano = System.nanoTime();
                    // Counted on the way out rather than on the way back, so a shot is reported
                    // the moment the ball has actually been pushed.
                    shotsFired++;
                }
                break;
            }

            case RAPID:
                break;   // handled above

            case RETURNING:
                if (elapsedMs >= RobotConstants.Feed.RETURN_MS) {
                    state = State.IDLE;
                    stateEnteredNano = System.nanoTime();
                }
                break;
        }
    }

    /**
     * Continuous feeding: one ball = the wheel falls BALL_DROP_RPM below its latest peak. Re-arms
     * once the wheel climbs BALL_REARM_RISE_RPM off its low point, so balls that come before the
     * wheel is fully back are still counted.
     */
    private void countDip() {
        if (shooter == null || shooter.getTargetRpm() <= 0) return;
        double rpm = shooter.getCurrentRpm();
        if (dipArmed) {
            if (Double.isNaN(dipPeak) || rpm > dipPeak) dipPeak = rpm;
            if (dipPeak - rpm > RobotConstants.Feed.BALL_DROP_RPM) {
                shotsFired++;
                dipArmed = false;
                dipLow = rpm;
            }
        } else {
            dipLow = Math.min(dipLow, rpm);
            if (rpm - dipLow > RobotConstants.Feed.BALL_REARM_RISE_RPM) {
                dipArmed = true;
                dipPeak = rpm;
            }
        }
    }

    private double dipPeak = Double.NaN, dipLow;

    /** The ball hit the wheel: speed fell DIP_RPM below target. Needs a shooter that is running. */
    private boolean flywheelDipped() {
        if (shooter == null || shooter.getTargetRpm() <= 0) return false;
        return shooter.getTargetRpm() - shooter.getCurrentRpm() > RobotConstants.Feed.DIP_RPM;
    }

    public String getStatusText() {
        return String.format("%s %s fired %d queued %d transfer %s",
                kicker != null ? "kicker" : "belt", state, shotsFired, queued,
                transferRunning ? "on" : "off");
    }

    // ==============================================================================================
    // Ivy commands, for autos
    // ==============================================================================================

    public Command runTransferCommand()  { return instant(this::runTransfer); }
    public Command stopTransferCommand() { return instant(this::stopTransfer); }
    public Command resetCountCommand()   { return instant(this::resetCount); }

    /** Queue one ball and finish immediately; use {@link #waitForIdle()} to wait for it. */
    public Command requestShotCommand() { return instant(this::requestShot); }

    /** Completes once the kicker is home and nothing is pending. */
    public Command waitForIdle() { return waitUntil(this::isIdle); }

    /** Completes once {@code n} shots have been fired since the last {@link #resetCount()}. */
    public Command waitForShots(int n) { return waitUntil(() -> shotsFired >= n); }
}
