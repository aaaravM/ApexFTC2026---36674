package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.Feeder;

/**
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
        // The raw servo, so positions can be driven directly while hunting for the end stops.
        Servo kicker = hardwareMap.get(Servo.class, RobotConstants.Names.KICKER);
        Feeder feeder = new Feeder(hardwareMap);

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
}
