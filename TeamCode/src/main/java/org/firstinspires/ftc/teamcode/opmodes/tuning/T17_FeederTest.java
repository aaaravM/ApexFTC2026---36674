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
 * Load the hopper, press <b>A</b>, and count. One press must equal exactly one ball leaving. If
 * two go, {@code KICK_MS} is too long or {@code HOME} is not clearing the path. If none goes,
 * {@code KICK} is too shallow or {@code KICK_MS} too short.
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
 *   right bumper     transfer belt forward (hold)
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
        boolean directDrive = true;

        boolean upWas = false, downWas = false, leftWas = false, rightWas = false;
        boolean xWas = false, yWas = false, aWas = false, bWas = false;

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

            // A hands control to the real Feeder, so what is being tested is the production state
            // machine and the committed KICK_MS / RETURN_MS, not a hand-rolled approximation.
            if (gamepad1.a && !aWas) { directDrive = false; feeder.requestShot(); }
            aWas = gamepad1.a;

            if (gamepad1.b && !bWas) feeder.resetCount();
            bWas = gamepad1.b;

            if (gamepad1.right_bumper)     feeder.runTransfer();
            else if (gamepad1.left_bumper) feeder.reverseTransfer();
            else                           feeder.stopTransfer();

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
            telemetry.addData("Feeder", feeder.getStatusText());
            telemetry.addData("KICK_MS / RETURN_MS", "%.0f / %.0f",
                    RobotConstants.Feed.KICK_MS, RobotConstants.Feed.RETURN_MS);
            telemetry.addLine();
            telemetry.addLine("A must send exactly ONE ball. Two means KICK_MS too long or");
            telemetry.addLine("HOME not clearing the path; none means KICK too shallow.");
            telemetry.addLine("Write HOME and KICK into RobotConstants.Feed -- nothing is saved.");
            telemetry.update();
        }

        feeder.stopTransfer();
    }
}
