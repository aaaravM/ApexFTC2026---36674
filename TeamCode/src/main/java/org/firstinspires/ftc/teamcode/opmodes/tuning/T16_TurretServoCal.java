package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

/**
 * Measures the two turret constants that cannot be derived: {@code KS} and
 * {@code RATE_AT_FULL_RAD_S}. <b>Run this before T9, T10 or any auto.</b>
 *
 * <h2>Why these two and nothing else</h2>
 * Every other turret gain is expressed against them. {@code KP_RATE} is rad/s of turret rate per
 * rad of error, so it is meaningless until the turret's actual rate at full power is known, and
 * the rate-to-power map is wrong at every point until the stiction floor is known. Tuning
 * {@code KP_RATE} first just bakes the error in these two into the gain.
 *
 * <p>Neither can be calculated. The nameplate gives servo speed at no load; what matters is the
 * rate through this gearbox, at this ring diameter, carrying this camera and its wiring.
 *
 * <h2>Stage 1 -- KS, the stiction floor</h2>
 * Hold <b>right bumper</b> to ramp power up from zero in small steps. Watch the turret and release
 * the <i>instant</i> it starts to creep. The power at that moment is {@code KS}.
 *
 * <p>Do it three or four times from different starting angles and take the largest. Stiction is
 * not uniform around the ring -- a tight spot, a cable drag, a flat on a gear -- and a floor that
 * only clears the easy part of the travel leaves the turret parked short of the setpoint
 * <i>sometimes</i>, which is far harder to diagnose than never arriving at all.
 *
 * <h2>Stage 2 -- RATE_AT_FULL, the rate at full power</h2>
 * Put a tape mark on the ring and a matching one on the chassis. Press <b>Y once</b>: the turret
 * runs at full power for exactly the burst time shown, then stops by itself. Measure how far it
 * turned, enter that angle with the dpad, and it prints the rate.
 *
 * <p>The OpMode times the burst, not a person. It used to time a held button, and the release is
 * reaction time: on 2026-12-07 a 0.158 s tap was reported as 615 deg/s, about four times what the
 * servos can do through this gearing. A fixed burst removes the timing error, leaving only the
 * angle to read.
 *
 * <p>The burst starts SHORT (0.25 s) so an unexpectedly fast turret cannot reach a hard stop.
 * Aim for 60-150 degrees of turn: lengthen the burst with the right trigger if it turned less.
 * A very short turn is skewed by the servos' spin-up. <b>There are no software limits in this
 * OpMode</b>: start from straight forward and mind the wiring.
 *
 * <h2>Controls</h2>
 * <pre>
 *   right bumper (hold)  Stage 1: ramp power up from 0; release when it first creeps
 *   left bumper          stop everything, reset the ramp to 0
 *   Y (press once)       Stage 2: full power for the burst time, then stop by itself
 *   right/left trigger   burst time +/- 0.05 s
 *   X                    direction for both stages: left / right
 *   dpad up/down         angle it turned +/- 5 deg   (for the rate calculation)
 *   dpad left/right      angle it turned +/- 1 deg
 *   B                    clear the measurements
 * </pre>
 */
@TeleOp(name = "T16 Turret Servo Cal", group = "Tuning")
public class T16_TurretServoCal extends LinearOpMode {

    private static final double RAMP_PER_SEC = 0.12;   // slow enough to catch the creep point

    @Override
    public void runOpMode() {
        Turret turret = new Turret(hardwareMap);

        if (turret.getMode() != Turret.Mode.CR_SERVO) {
            telemetry.addLine("USE_POSITION_SERVOS is true, so there is nothing to calibrate:");
            telemetry.addLine("a positional servo closes its own loop and reports its own angle.");
            telemetry.addLine("This OpMode is only for the continuous-servo turret.");
            telemetry.update();
            waitForStart();
            return;
        }

        turret.enable();
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
        telemetry.setMsTransmissionInterval(50);

        telemetry.addLine("T16 Turret Servo Cal");
        telemetry.addLine();
        telemetry.addLine("KEEP THE TURRET AWAY FROM ITS HARD STOPS.");
        telemetry.addLine("There are no software limits in this OpMode.");
        telemetry.addLine();
        telemetry.addLine("Stage 1: hold R1, release the moment the turret creeps  -> KS");
        telemetry.addLine("Stage 2: mark the ring, press Y once, measure the turn   -> RATE_AT_FULL");
        telemetry.addLine();
        telemetry.addLine("Press START.");
        telemetry.update();
        waitForStart();

        double ramp = 0;
        double ksCandidate = -1;
        double sweptDeg = 90;
        double lastSweepSec = -1;
        double burstSec = 0.25;
        boolean bursting = false;
        boolean sweepLeft = true;

        boolean rbWas = false, yWas = false, xWas = false, bWas = false;
        boolean rtWas = false, ltWas = false;
        boolean upWas = false, downWas = false, leftWas = false, rightWas = false;
        long sweepStartNano = 0;
        long lastNano = System.nanoTime();

        while (opModeIsActive()) {
            long now = System.nanoTime();
            double dt = (now - lastNano) / 1e9;
            lastNano = now;
            if (dt <= 0 || dt > 0.25) dt = 0.02;

            // ---- Stage 1: ramp to find the stiction floor --------------------------------
            // Every new press starts from ZERO. It used to resume from wherever the last attempt
            // stopped, so each repeat "from a different angle" began at the previous answer and
            // could only report the same value or a higher one -- not a fresh measurement.
            boolean ramping = gamepad1.right_bumper && !bursting;
            if (ramping && !rbWas) ramp = 0;
            if (ramping) {
                ramp = Math.min(1.0, ramp + RAMP_PER_SEC * dt);
                turret.setRawPower(sweepLeft ? ramp : -ramp);
            } else if (rbWas) {
                // Released: whatever it took to start moving is the candidate.
                ksCandidate = ramp;
                turret.setRawPower(0);
            }
            rbWas = ramping;

            // ---- Stage 2: fixed-length full-power burst ---------------------------------
            boolean rt = gamepad1.right_trigger > 0.5, lt = gamepad1.left_trigger > 0.5;
            if (rt && !rtWas && !bursting) burstSec = Math.min(1.5, burstSec + 0.05);
            rtWas = rt;
            if (lt && !ltWas && !bursting) burstSec = Math.max(0.10, burstSec - 0.05);
            ltWas = lt;

            if (gamepad1.y && !yWas && !bursting && !ramping) {
                bursting = true;
                sweepStartNano = now;
            }
            yWas = gamepad1.y;
            if (bursting) {
                double t = (now - sweepStartNano) / 1e9;
                if (t >= burstSec) {
                    // The time power was actually ON: from the command that started it to the
                    // one that stops it, so a slow loop is measured rather than assumed away.
                    turret.setRawPower(0);
                    bursting = false;
                    lastSweepSec = t;
                } else {
                    turret.setRawPower(sweepLeft ? 1.0 : -1.0);
                }
            }

            // Left bumper stops everything, including a burst in progress.
            if (gamepad1.left_bumper) { ramp = 0; bursting = false; turret.setRawPower(0); }

            if (!ramping && !bursting) turret.setRawPower(0);

            // ---- Entry of the angle actually swept --------------------------------------
            if (gamepad1.dpad_up && !upWas) sweptDeg += 5;
            upWas = gamepad1.dpad_up;
            if (gamepad1.dpad_down && !downWas) sweptDeg = Math.max(5, sweptDeg - 5);
            downWas = gamepad1.dpad_down;
            if (gamepad1.dpad_right && !rightWas) sweptDeg += 1;
            rightWas = gamepad1.dpad_right;
            if (gamepad1.dpad_left && !leftWas) sweptDeg = Math.max(5, sweptDeg - 1);
            leftWas = gamepad1.dpad_left;

            if (gamepad1.x && !xWas && !bursting && !ramping) sweepLeft = !sweepLeft;
            xWas = gamepad1.x;

            if (gamepad1.b && !bWas) { ksCandidate = -1; lastSweepSec = -1; ramp = 0; }
            bWas = gamepad1.b;

            // ---- Report -----------------------------------------------------------------
            telemetry.addLine("STAGE 1 -- KS (hold R1, release on first creep)");
            telemetry.addData("  direction (X)", sweepLeft ? "LEFT / CCW" : "RIGHT / CW");
            telemetry.addData("  ramp now", "%.3f", ramp);
            if (ksCandidate >= 0) {
                telemetry.addData("  KS measured", "%.3f   (committed: %.3f)",
                        ksCandidate, RobotConstants.Turret.KS);
                telemetry.addLine("  Repeat from 3-4 angles, BOTH directions, KEEP THE LARGEST.");
            } else {
                telemetry.addLine("  not measured yet");
            }
            if (ramp > 0.4) {
                telemetry.addLine("  Still not moving past 0.4? The servos are probably FIGHTING:");
                telemetry.addLine("  stop and run T14 before measuring anything here.");
            }
            telemetry.addLine();

            telemetry.addLine("STAGE 2 -- RATE_AT_FULL (press Y once, measure the turn)");
            telemetry.addData("  direction (X)", sweepLeft ? "LEFT / CCW" : "RIGHT / CW");
            telemetry.addData("  burst time (RT/LT)", "%.2f s%s", burstSec,
                    bursting ? "   RUNNING" : "");
            telemetry.addData("  angle it turned (dpad)", "%.0f deg", sweptDeg);
            if (lastSweepSec > 0) {
                double radPerSec = Math.toRadians(sweptDeg) / lastSweepSec;
                telemetry.addData("  last burst lasted", "%.3f s", lastSweepSec);
                telemetry.addData("  RATE_AT_FULL", "%.3f rad/s  (%.0f deg/s)",
                        radPerSec, Math.toDegrees(radPerSec));
                telemetry.addData("  committed", "%.3f rad/s  (%.0f deg/s)",
                        RobotConstants.Turret.RATE_AT_FULL_RAD_S,
                        Math.toDegrees(RobotConstants.Turret.RATE_AT_FULL_RAD_S));
                telemetry.addLine("  Set the dpad angle to how far it REALLY turned, then read.");
                if (sweptDeg < 60) {
                    telemetry.addLine("  Under 60 deg: squeeze RT for a longer burst and redo.");
                }
            } else {
                telemetry.addLine("  not measured yet");
            }
            telemetry.addLine();
            telemetry.addLine("Write both into RobotConstants.Turret. Nothing here is saved.");
            telemetry.addLine("Then tune KP_RATE with MAX_POWER still at 0.3.");
            telemetry.update();
        }

        turret.stop();
    }
}
