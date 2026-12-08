package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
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
 * <h2>The state machine</h2>
 * <pre>
 *   IDLE --requestShot()--&gt; KICKING --(KICK_MS)--&gt; RETURNING --(RETURN_MS)--&gt; IDLE
 * </pre>
 * Non-blocking: {@link #update()} advances it from the OpMode loop. Nothing here sleeps, because a
 * sleep in an FTC loop also stops odometry, vision and the turret.
 */
public class Feeder {

    private enum State { IDLE, KICKING, RETURNING }

    private final Servo kicker;
    private final DcMotorEx transfer;

    private State state = State.IDLE;
    private long stateEnteredNano;
    private int queued;
    private int shotsFired;
    private boolean transferRunning;

    // Start as the committed constants. Only T17 changes them, so it can fire through this real
    // state machine with positions that have not been written into RobotConstants yet.
    private double homePos = RobotConstants.Feed.KICKER_HOME;
    private double kickPos = RobotConstants.Feed.KICKER_KICK;
    private double kickMs = RobotConstants.Feed.KICK_MS;

    public Feeder(HardwareMap hardwareMap) {
        kicker = hardwareMap.get(Servo.class, RobotConstants.Names.KICKER);

        // NOTE: "transfer" is a DcMotorEx on this robot, not a CRServo. TeleOpMain used to fetch it
        // as CRServo and threw at init the moment it was enabled; TeleOpBasic, T7 and T13 all fetch
        // it as DcMotorEx, which is what the config actually contains.
        transfer = hardwareMap.get(DcMotorEx.class, RobotConstants.Names.FEEDER);
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        kicker.setPosition(homePos);
        stopTransfer();
    }

    // ==============================================================================================
    // Transfer belt
    // ==============================================================================================

    /** Run the transfer, which walks balls up to the kicker. */
    public void runTransfer() {
        transfer.setPower(RobotConstants.Feed.TRANSFER_POWER);
        transferRunning = true;
    }

    public void reverseTransfer() {
        transfer.setPower(-RobotConstants.Feed.TRANSFER_POWER);
        transferRunning = true;
    }

    public void stopTransfer() {
        transfer.setPower(0);
        transferRunning = false;
    }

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

    // ==============================================================================================
    // Shots
    // ==============================================================================================

    /** Queue exactly one ball. Safe to call repeatedly; each call adds one. */
    public void requestShot() { queued++; }

    /** Queue {@code n} balls. */
    public void requestShots(int n) { if (n > 0) queued += n; }

    /** Abandon anything not yet fired, and park the kicker. */
    public void cancelQueued() {
        queued = 0;
        if (state != State.IDLE) {
            kicker.setPosition(homePos);
            state = State.RETURNING;
            stateEnteredNano = System.nanoTime();
        }
    }

    public int getShotsFired() { return shotsFired; }

    public int getQueued() { return queued; }

    public void resetCount() { shotsFired = 0; }

    /** True when the kicker is home and nothing is waiting to fire. */
    public boolean isIdle() { return state == State.IDLE && queued == 0; }

    /** Advance the state machine. Call once per loop. */
    public void update() {
        double elapsedMs = (System.nanoTime() - stateEnteredNano) / 1e6;

        switch (state) {
            case IDLE:
                if (queued > 0) {
                    queued--;
                    kicker.setPosition(kickPos);
                    state = State.KICKING;
                    stateEnteredNano = System.nanoTime();
                }
                break;

            case KICKING:
                if (elapsedMs >= kickMs) {
                    kicker.setPosition(homePos);
                    state = State.RETURNING;
                    stateEnteredNano = System.nanoTime();
                    // Counted on the way out rather than on the way back, so a shot is reported
                    // the moment the ball has actually been pushed.
                    shotsFired++;
                }
                break;

            case RETURNING:
                if (elapsedMs >= RobotConstants.Feed.RETURN_MS) {
                    state = State.IDLE;
                    stateEnteredNano = System.nanoTime();
                }
                break;
        }
    }

    public String getStatusText() {
        return String.format("%s fired %d queued %d transfer %s",
                state, shotsFired, queued, transferRunning ? "on" : "off");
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
