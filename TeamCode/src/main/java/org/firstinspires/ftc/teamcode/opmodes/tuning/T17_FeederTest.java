package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.Feeder;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

/**
 * Tests the feed and compares two ways of shooting.
 *
 * <h2>BELT MODE -- the robot as it is today</h2>
 * The robot has no kicker (none in the 2026-12-07 configuration, and confirmed by the team), so
 * this OpMode runs {@link #runBeltMode} whenever no "kicker" is configured. Shooting runs the
 * intake and transfer continuously at full power with no pauses, the team's way: one-ball bursts
 * sent two balls at a time on this robot, and the team wants every ball out as fast as possible.
 *
 * <p>The flywheel is ON in belt mode. Balls are launched: aim the robot at a wall or net.
 * <pre>
 *   A  (Cross)          flywheel on / off              (starts at 2350 rpm, the team's speed)
 *   dpad up/down        flywheel RPM +/- 50
 *   dpad left/right     switch shooting style: HOLD  or  ONE CLICK
 *   RT (R2)             shoot.  HOLD: fires until you let go.  ONE CLICK: one tap fires 4.
 *   hold RB / LB (R1/L1) transfer up / down
 *   Y  (Triangle)       intake in, on / off
 *   hold X (Square)     intake out
 *   B  (Circle)         stop everything
 *   Share / Back        reset the shot counter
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

    /** The two shooting styles the team wants to compare (2026-12-07). */
    private enum Style { HOLD, ONE_CLICK }

    /**
     * BELT MODE: no kicker. Shooting is continuous intake + transfer, the team's way. Two styles,
     * switched with the d-pad left/right:
     * <ul>
     *   <li><b>HOLD</b>: hold RT, balls fire non-stop until you let go.</li>
     *   <li><b>ONE CLICK</b>: tap RT once, it fires {@link RobotConstants.Feed#VOLLEY_BALLS} balls
     *       and stops by itself.</li>
     * </ul>
     * Both wait for READY before the first ball, then never stop to wait again.
     */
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

        double testRpm = Math.min(RobotConstants.Shoot.DEFAULT_RPM, RobotConstants.Shoot.MAX_FLYWHEEL_RPM);
        boolean flywheelOn = false;
        boolean wasReady = false;
        boolean intakeOn = false;
        boolean rtHeld = false;   // with hysteresis, so a trigger flicker cannot stop a hold
        Style style = Style.HOLD;
        String note = "";

        boolean aWas = false, bWas = false, yWas = false, backWas = false;
        boolean upWas = false, downWas = false, leftWas = false, rightWas = false;

        while (opModeIsActive()) {
            shooter.update();   // once per loop: reads the speed, sets the power

            // ---- A / Cross: flywheel on/off ----
            if (gamepad1.a && !aWas) {
                flywheelOn = !flywheelOn;
                if (!flywheelOn) { shooter.idle(); feeder.cancelQueued(); }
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
            if (ready && !wasReady) gamepad1.rumble(250);   // buzz when it becomes READY
            wasReady = ready;

            // ---- d-pad left/right: shooting style ----
            if ((gamepad1.dpad_left && !leftWas) || (gamepad1.dpad_right && !rightWas)) {
                style = (style == Style.HOLD) ? Style.ONE_CLICK : Style.HOLD;
                feeder.cancelQueued();
                note = "";
            }
            leftWas = gamepad1.dpad_left;
            rightWas = gamepad1.dpad_right;

            // ---- RT / R2: shoot ----
            boolean rtPressed = false;
            if (!rtHeld && gamepad1.right_trigger > 0.5) { rtHeld = true; rtPressed = true; }
            else if (rtHeld && gamepad1.right_trigger < 0.2) rtHeld = false;

            if (rtPressed && !flywheelOn) note = "Flywheel is OFF. Press A (Cross) first.";

            if (style == Style.HOLD) {
                // Starts at READY, then keeps feeding non-stop until RT is let go.
                boolean feed = rtHeld && flywheelOn && (ready || feeder.isRapidFiring());
                feeder.setRapidFire(feed);
                if (rtHeld && flywheelOn && !feed) note = "Holding RT: waiting for READY...";
                else if (feed) note = "";
            } else {
                feeder.setRapidFire(false);
                if (rtPressed && flywheelOn) {
                    if (feeder.isVolleyActive()) {
                        feeder.cancelQueued();
                        note = "Volley cancelled.";
                    } else {
                        feeder.startVolley(RobotConstants.Feed.VOLLEY_BALLS);
                        note = "";
                    }
                }
            }

            // ---- B / Circle: stop everything ----
            if (gamepad1.b && !bWas) {
                flywheelOn = false;
                intakeOn = false;
                shooter.idle();
                feeder.cancelQueued();
                note = "Stopped everything.";
            }
            bWas = gamepad1.b;

            // ---- Back / Share: reset count ----
            if (gamepad1.back && !backWas) feeder.resetCount();
            backWas = gamepad1.back;

            // ---- Transfer by hand: hold RB up, hold LB down ----
            if (gamepad1.right_bumper)     feeder.manualTransfer(RobotConstants.Feed.TRANSFER_POWER);
            else if (gamepad1.left_bumper) feeder.manualTransfer(-RobotConstants.Feed.TRANSFER_POWER);
            else                           feeder.manualTransfer(0);

            // ---- Intake by hand: Y toggles it IN, hold X runs it OUT ----
            if (gamepad1.y && !yWas) intakeOn = !intakeOn;
            yWas = gamepad1.y;
            if (gamepad1.x)        feeder.manualIntake(-Intake.MAIN_POWER);
            else if (intakeOn)     feeder.manualIntake(Intake.MAIN_POWER);
            else                   feeder.manualIntake(0);

            feeder.update();

            // ---- Screen ----
            double rpm = shooter.getCurrentRpm();
            if (feeder.isRapidFiring()) {
                telemetry.addLine(">>>>>>>>>>  SHOOTING  <<<<<<<<<<");
            } else if (feeder.isVolleyActive()) {
                telemetry.addLine("ONE CLICK: waiting for READY, then fires...");
            } else if (!flywheelOn) {
                telemetry.addLine("FLYWHEEL: OFF   -> press A (Cross) to start");
            } else if (ready) {
                telemetry.addLine("#####  FLYWHEEL: READY  -> RT to shoot  #####");
            } else {
                telemetry.addLine(String.format("FLYWHEEL: spinning up ... %.0f of %.0f rpm", rpm, testRpm));
            }
            telemetry.addLine();
            telemetry.addData("Shooting style", style == Style.HOLD
                    ? "HOLD RT = fire until you let go   (d-pad L/R)"
                    : String.format("ONE CLICK = tap RT, fires %d   (d-pad L/R)",
                            RobotConstants.Feed.VOLLEY_BALLS));
            telemetry.addData("Speed", "%.0f / %.0f rpm  (d-pad up/down)", rpm, testRpm);
            telemetry.addData("Motor power", "%.2f   battery %.1f V", shooter.getPower(),
                    shooter.getBatteryVolts());
            String fault = shooter.getFaultText();
            if (fault != null) telemetry.addLine("!! " + fault);
            telemetry.addLine();
            telemetry.addData("Shots counted", "%d   (Share/Back resets)", feeder.getShotsFired());
            telemetry.addData("Last shooting", feeder.getLastBurstEnd());
            telemetry.addData("Transfer", gamepad1.right_bumper ? "UP (RB)"
                    : gamepad1.left_bumper ? "DOWN (LB)" : feeder.isRapidFiring() ? "UP (shooting)" : "off");
            telemetry.addData("Intake", gamepad1.x ? "OUT (X)" : feeder.isRapidFiring() ? "IN (shooting)"
                    : intakeOn ? "IN (Y toggles)" : "off   (Y toggles)");
            if (!note.isEmpty()) telemetry.addLine(">> " + note);
            telemetry.addLine();
            telemetry.addLine("RB/LB hold = transfer up/down   Y = intake on/off");
            telemetry.addLine("X hold = intake out   A = flywheel   B = STOP ALL");
            telemetry.update();
        }

        feeder.cancelQueued();
        feeder.manualTransfer(0);
        feeder.manualIntake(0);
        shooter.idle();
    }
}

