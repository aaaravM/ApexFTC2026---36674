package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.Feeder;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

/**
 * Proves the one-ball-at-a-time feed the autonomous depends on.
 *
 * <h2>BELT MODE -- the robot as it is today</h2>
 * The robot has no kicker (none in the 2026-12-07 configuration, and confirmed by the team), so
 * this OpMode runs {@link #runBeltMode} whenever no "kicker" is configured. There, one shot is one
 * burst of the transfer belt, and the only thing to tune is how long that burst is:
 * {@code RobotConstants.Feed.FEED_PULSE_MS}.
 *
 * <p>The flywheel is ON in belt mode, because a ball pushed into a stopped wheel just jams against
 * it and proves nothing. Balls are launched: aim the robot at a wall or net.
 *
 * <p>Buttons follow the team's ApexTeleOp where they overlap (A/Cross flywheel, d-pad RPM,
 * R1/L1 feed, B/Circle stop), and feeding runs the intake WITH the transfer, as the team's code
 * does. The transfer alone at low power did not move the balls.
 * <pre>
 *   A  (Cross)        flywheel on / off              (starts at 2350 rpm, the team's speed)
 *   dpad up/down      flywheel RPM +/- 50
 *   hold RB  (R1)     intake + transfer forward, full power  -- load balls
 *   hold LB  (L1)     intake + transfer backward             -- clear a jam
 *   tap RT  (R2)      FIRE ONE BALL (only when the screen says READY)
 *   hold RT (R2)      RAPID FIRE: intake + transfer keep running until RT is let go
 *   dpad right/left   longest burst +/- 25 ms
 *   X  (Square)       reset the shot counter
 *   B  (Circle)       stop everything
 * </pre>
 *
 * <h2>KICKER MODE -- only if a servo named "kicker" is ever configured</h2>
 * Sets the kicker's two positions and proves the one-ball-at-a-time feed. <b>Run this with the
 * flywheel OFF.</b>
 *
 * <h2>Flywheel off, and not as a formality</h2>
 * A kicker position that overtravels puts a servo horn into a wheel turning at 2700 RPM. Find the
 * end stops with nothing spinning, then check the timing, and only then run it with the shooter
 * live.
 *
 * <h2>What each position has to achieve</h2>
 * <ul>
 *   <li><b>HOME</b> must be fully clear of the ball path, or the transfer cannot walk the next ball
 *       into place and the second shot of a three-shot auto never happens.</li>
 *   <li><b>KICK</b> must push one ball completely into the wheel and <i>no further</i>. Too shallow
 *       and the ball is nudged rather than fed; too deep and the horn reaches the flywheel.</li>
 * </ul>
 *
 * <h2>Then check it feeds ONE ball, not a handful</h2>
 * Load the hopper, turn the transfer ON with <b>right bumper</b> (the auto runs it the whole time
 * it shoots, so test it that way), press <b>A</b>, and count. One press must equal exactly one
 * ball leaving. If two go, {@code KICK_MS} is too long or {@code HOME} is not clearing the path.
 * If none goes, {@code KICK} is too shallow or {@code KICK_MS} too short. If balls pass with NO
 * press while the transfer runs, nothing is holding them back from the wheel at HOME -- that is
 * a mechanical problem the auto cannot work around.
 *
 * <p>A fires with the HOME, KICK and KICK_MS shown on screen, including ones set this session and
 * not yet written into the code, so you can set a position and test it straight away.
 *
 * <p>This is the behaviour the autonomous depends on: the HIVE tips at three POLLEN and the robot
 * starts with four, so "about a second of transfer power" either wastes the spare or throws two
 * balls at a flywheel that has only recovered for one.
 *
 * <h2>Controls</h2>
 * <pre>
 *   dpad up/down     live position +/- 0.01        (drives the servo directly)
 *   dpad left/right  live position +/- 0.002       (fine)
 *   X                store live position as HOME
 *   Y                store live position as KICK
 *   A                fire ONE ball through the real state machine
 *   right trigger    KICK_MS + 10
 *   left trigger     KICK_MS - 10
 *   right bumper     transfer belt forward ON / OFF (toggle, as in the auto)
 *   left bumper      transfer belt reverse (hold), to clear a jam
 *   B                reset the shot counter
 * </pre>
 */
@TeleOp(name = "T17 Feeder Test", group = "Tuning")
public class T17_FeederTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        Feeder probe = new Feeder(hardwareMap);
        if (!probe.hasKicker()) {
            Shooter shooter = new Shooter(hardwareMap);
            runBeltMode(new Feeder(hardwareMap, shooter), shooter);
            return;
        }
        Feeder feeder = probe;

        // The raw servo, so positions can be driven directly while hunting for the end stops.
        Servo kicker = hardwareMap.get(Servo.class, RobotConstants.Names.KICKER);

        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
        telemetry.setMsTransmissionInterval(50);
        telemetry.addLine("T17 Feeder Test");
        telemetry.addLine();
        telemetry.addLine("FLYWHEEL OFF. A kicker that overtravels reaches the wheel.");
        telemetry.addLine();
        telemetry.addLine("Press START.");
        telemetry.update();
        waitForStart();

        double live = RobotConstants.Feed.KICKER_HOME;
        double home = RobotConstants.Feed.KICKER_HOME;
        double kick = RobotConstants.Feed.KICKER_KICK;
        double kickMs = RobotConstants.Feed.KICK_MS;
        boolean directDrive = true;
        boolean transferOn = false;

        boolean upWas = false, downWas = false, leftWas = false, rightWas = false;
        boolean xWas = false, yWas = false, aWas = false, bWas = false;
        boolean rbWas = false, rtWas = false, ltWas = false;

        while (opModeIsActive()) {
            if (gamepad1.dpad_up && !upWas)       { live = Math.min(1, live + 0.01); directDrive = true; }
            upWas = gamepad1.dpad_up;
            if (gamepad1.dpad_down && !downWas)   { live = Math.max(0, live - 0.01); directDrive = true; }
            downWas = gamepad1.dpad_down;
            if (gamepad1.dpad_right && !rightWas) { live = Math.min(1, live + 0.002); directDrive = true; }
            rightWas = gamepad1.dpad_right;
            if (gamepad1.dpad_left && !leftWas)   { live = Math.max(0, live - 0.002); directDrive = true; }
            leftWas = gamepad1.dpad_left;

            if (gamepad1.x && !xWas) home = live;
            xWas = gamepad1.x;
            if (gamepad1.y && !yWas) kick = live;
            yWas = gamepad1.y;

            boolean rt = gamepad1.right_trigger > 0.5, lt = gamepad1.left_trigger > 0.5;
            if (rt && !rtWas) kickMs += 10;
            rtWas = rt;
            if (lt && !ltWas) kickMs = Math.max(10, kickMs - 10);
            ltWas = lt;

            // The real Feeder fires with what is on screen. It used to fire with the COMMITTED
            // HOME/KICK no matter what X and Y had stored, so "set the positions, then press A"
            // tested the old numbers and only looked like it tested the new ones.
            feeder.setKickerPositions(home, kick);
            feeder.setKickMs(kickMs);

            // A hands control to the real Feeder, so what is being tested is the production state
            // machine and RETURN_MS, not a hand-rolled approximation.
            if (gamepad1.a && !aWas) { directDrive = false; feeder.requestShot(); }
            aWas = gamepad1.a;

            if (gamepad1.b && !bWas) feeder.resetCount();
            bWas = gamepad1.b;

            if (gamepad1.right_bumper && !rbWas) transferOn = !transferOn;
            rbWas = gamepad1.right_bumper;

            if (gamepad1.left_bumper) feeder.reverseTransfer();
            else if (transferOn)      feeder.runTransfer();
            else                      feeder.stopTransfer();

            if (directDrive && feeder.isIdle()) kicker.setPosition(live);
            feeder.update();

            telemetry.addData("live position", "%.3f  %s", live,
                    directDrive ? "(driving directly)" : "(Feeder has control)");
            telemetry.addLine();
            telemetry.addData("HOME (X to set)", "%.3f   committed %.3f%s", home,
                    RobotConstants.Feed.KICKER_HOME,
                    Math.abs(home - RobotConstants.Feed.KICKER_HOME) > 1e-9 ? "  CHANGED" : "");
            telemetry.addData("KICK (Y to set)", "%.3f   committed %.3f%s", kick,
                    RobotConstants.Feed.KICKER_KICK,
                    Math.abs(kick - RobotConstants.Feed.KICKER_KICK) > 1e-9 ? "  CHANGED" : "");
            telemetry.addLine();
            telemetry.addData("KICK_MS (RT/LT)", "%.0f   committed %.0f%s", kickMs,
                    RobotConstants.Feed.KICK_MS,
                    Math.abs(kickMs - RobotConstants.Feed.KICK_MS) > 1e-9 ? "  CHANGED" : "");
            telemetry.addData("RETURN_MS", "%.0f", RobotConstants.Feed.RETURN_MS);
            telemetry.addData("Transfer (RB toggle)", gamepad1.left_bumper ? "REVERSE"
                    : transferOn ? "ON (as in the auto)" : "off");
            telemetry.addData("Feeder", feeder.getStatusText());
            telemetry.addLine();
            telemetry.addLine("Transfer ON, then A must send exactly ONE ball. Two means");
            telemetry.addLine("KICK_MS too long or HOME not clearing the path; none means");
            telemetry.addLine("KICK too shallow or KICK_MS too short.");
            telemetry.addLine("Write HOME, KICK, KICK_MS into RobotConstants.Feed -- nothing is saved.");
            telemetry.update();
        }

        feeder.stopTransfer();
    }

    /**
     * BELT MODE: no kicker, so one shot is one burst of intake + transfer, ended by the flywheel's
     * RPM dip (or the time limit). Runs the same Feeder state machine and Shooter the auto uses.
     */
    /** Hold RT at least this long (after a READY press) and it becomes rapid fire. */
    private static final double RAPID_HOLD_SEC = 0.4;

    private void runBeltMode(Feeder feeder, Shooter shooter) {
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
        telemetry.setMsTransmissionInterval(50);
        telemetry.addLine("T17 FEEDER TEST");
        telemetry.addLine();
        telemetry.addLine("Balls WILL fly. Point the robot at a wall or net.");
        telemetry.addLine("Safety glasses on. Hands away from the flywheel.");
        telemetry.addLine();
        if (!feeder.hasIntake()) telemetry.addLine("!! No 'intakemain' in the config: transfer only.");
        telemetry.addLine("Press START (the triangle play button).");
        telemetry.update();
        waitForStart();

        double pulseMs = RobotConstants.Feed.FEED_PULSE_MS;
        double testRpm = Math.min(RobotConstants.Shoot.DEFAULT_RPM, RobotConstants.Shoot.MAX_FLYWHEEL_RPM);
        boolean flywheelOn = false;
        boolean wasReady = false;
        String note = "";

        boolean aWas = false, bWas = false, xWas = false, rtWas = false;
        boolean rtAccepted = false;
        double rtDownSec = 0;
        boolean upWas = false, downWas = false, leftWas = false, rightWas = false;

        while (opModeIsActive()) {
            shooter.update();   // once per loop: reads the speed, sets the power

            // ---- A / Cross: flywheel on/off ----
            if (gamepad1.a && !aWas) {
                flywheelOn = !flywheelOn;
                if (!flywheelOn) shooter.idle();
                note = "";
            }
            aWas = gamepad1.a;

            // ---- d-pad up/down: RPM ----
            if (gamepad1.dpad_up && !upWas) {
                testRpm = Math.min(RobotConstants.Shoot.MAX_FLYWHEEL_RPM, testRpm + 50);
            }
            upWas = gamepad1.dpad_up;
            if (gamepad1.dpad_down && !downWas) testRpm = Math.max(1000, testRpm - 50);
            downWas = gamepad1.dpad_down;

            if (flywheelOn) shooter.setTargetRpm(testRpm);
            boolean ready = flywheelOn && shooter.isAtSpeed();
            if (ready && !wasReady) gamepad1.rumble(250);   // buzz once when it becomes READY
            wasReady = ready;

            // ---- d-pad right/left: longest burst ----
            if (gamepad1.dpad_right && !rightWas) pulseMs += 25;
            rightWas = gamepad1.dpad_right;
            if (gamepad1.dpad_left && !leftWas) pulseMs = Math.max(50, pulseMs - 25);
            leftWas = gamepad1.dpad_left;
            feeder.setPulseMs(pulseMs);

            // ---- RT / R2: tap = one ball; hold = rapid fire (intake + transfer keep running) ----
            boolean rt = gamepad1.right_trigger > 0.5;
            if (rt && !rtWas) {
                rtDownSec = getRuntime();
                rtAccepted = ready;
                if (ready) {
                    feeder.requestShot();
                    note = "";
                } else if (!flywheelOn) {
                    note = "Flywheel is OFF. Press A (Cross) first.";
                } else {
                    note = "Not READY yet. Wait for the buzz, then RT.";
                }
            }
            if (!rt) rtAccepted = false;
            rtWas = rt;
            // Held past RAPID_HOLD_SEC after a press that started at READY: keep feeding until
            // RT is let go. The flywheel stays on and recovers between balls by itself.
            boolean rapid = rt && rtAccepted && flywheelOn
                    && getRuntime() - rtDownSec >= RAPID_HOLD_SEC;
            feeder.setRapidFire(rapid);

            // ---- X / Square: reset count ----
            if (gamepad1.x && !xWas) feeder.resetCount();
            xWas = gamepad1.x;

            // ---- B / Circle: stop everything ----
            if (gamepad1.b && !bWas) {
                flywheelOn = false;
                shooter.idle();
                feeder.cancelQueued();
                note = "Stopped everything.";
            }
            bWas = gamepad1.b;

            // ---- hold RB / LB: load by hand. The Feeder ignores this mid-shot. ----
            if (gamepad1.right_bumper)     feeder.manualFeed(+1);
            else if (gamepad1.left_bumper) feeder.manualFeed(-1);
            else                           feeder.manualFeed(0);

            feeder.update();

            // ---- Screen ----
            double rpm = shooter.getCurrentRpm();
            if (!flywheelOn) {
                telemetry.addLine("FLYWHEEL: OFF   -> press A (Cross) to start");
            } else if (ready) {
                telemetry.addLine("#########  FLYWHEEL: READY  -> press RT to shoot  #########");
            } else {
                telemetry.addLine(String.format("FLYWHEEL: spinning up ... %.0f of %.0f rpm", rpm, testRpm));
            }
            telemetry.addLine();
            telemetry.addData("Speed", "%.0f / %.0f rpm  (d-pad up/down)", rpm, testRpm);
            telemetry.addData("Motor power", "%.2f   battery %.1f V", shooter.getPower(),
                    shooter.getBatteryVolts());
            String fault = shooter.getFaultText();
            if (fault != null) telemetry.addLine("!! " + fault);
            telemetry.addLine();
            telemetry.addData("Shots fired", "%d   (X / Square resets)", feeder.getShotsFired());
            telemetry.addData("Last burst ended by", feeder.getLastBurstEnd());
            telemetry.addData("Longest burst", "%.0f ms   in code %.0f%s  (d-pad right/left)", pulseMs,
                    RobotConstants.Feed.FEED_PULSE_MS,
                    Math.abs(pulseMs - RobotConstants.Feed.FEED_PULSE_MS) > 1e-9 ? "  CHANGED" : "");
            telemetry.addData("Feed", feeder.isRapidFiring() ? "RAPID FIRE (holding RT)"
                    : gamepad1.right_bumper ? "LOADING (RB)"
                    : gamepad1.left_bumper ? "BACKWARD (LB)" : feeder.getStatusText());
            if (!note.isEmpty()) telemetry.addLine(">> " + note);
            telemetry.addLine();
            telemetry.addLine("1 Hold RB until the front ball almost touches the flywheel.");
            telemetry.addLine("2 Press A. Wait for READY (controller buzzes).");
            telemetry.addLine("3 TAP RT = one ball. Exactly 1 = good. 2 = d-pad LEFT. 0 = RIGHT.");
            telemetry.addLine("  HOLD RT = rapid fire until you let go.");
            telemetry.update();
        }

        feeder.manualFeed(0);
        feeder.cancelQueued();
        shooter.idle();
    }
}

