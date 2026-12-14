package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.TurretAutoAim;

/*
 * T16 - Servo turret auto-aim with the Arducam (tilted 12.5 deg up).
 * START with the turret pointing STRAIGHT AHEAD. No limit switches - be ready to press Circle.
 *
 * ===== GAMEPAD 1: AIMING =====
 *   Cross (X)           = auto-aim ON / OFF
 *   D-pad Left / Right  = manual turn (hold), uses the 180 deg limits
 *   R1 / L1             = AIM_KV up / down (snappiness)
 *   D-pad Up / Down     = MIN_POWER up / down (smallest push that still moves it)
 *   Triangle            = target: ANY -> RED goal -> BLUE goal
 *   Circle              = STOP
 *   Share               = RE-ZERO angle (turret pointing straight ahead)
 *   Square              = INVERT AIM (use if auto-aim turns AWAY from the tag)
 *
 * ===== GAMEPAD 2: CALIBRATION (no limits! go slow) =====
 *   STEP 1 - DIRECTION
 *     Cross  (hold) = servo 1 ONLY at +power   -> should turn LEFT
 *     Circle (hold) = servo 2 ONLY at +power   -> should turn LEFT
 *     Square        = flip servo 1             Triangle = flip servo 2
 *     D-pad Left (hold) = BOTH at +power -> must turn LEFT, smoothly, no buzzing
 *     D-pad Right(hold) = BOTH at -power -> must turn RIGHT
 *     R1 / L1 = calibration power +/- 0.1
 *   D-pad Up             = lag compensation ON / OFF
 *   STEP 2A - AUTO SPEED CALIBRATION WITH THE CAMERA (easiest, most accurate)
 *     Robot STILL, turret roughly pointed at a tag (tag near the middle of the picture).
 *     Press R2 on gamepad 2: the turret nudges left, then right, and the camera measures how
 *     many degrees it really moved -> DEG_PER_SEC_AT_FULL is set automatically.
 *   STEP 2 - SPEED, MANUAL (for the 180 deg limit)
 *     Turn the turret to its far RIGHT stop. Set power to 1.0 (R1).
 *     HOLD D-pad Left until it reaches the far LEFT stop, then release.
 *     T16 measures the time and computes DEG_PER_SEC_AT_FULL = 300 / (time x power).
 *     Press Share to USE that value now. Then turn it straight ahead and press GP1 Share.
 *
 *   Copy the "COPY INTO CODE" numbers into TurretAutoAim.java so they stick after a restart.
 */
@TeleOp(name = "T16 Turret Auto Aim (Arducam)", group = "Tuning")
public class T16_TurretAutoAim extends LinearOpMode {

    static final double MANUAL_POWER = 0.4;
    static final double TURRET_RANGE_DEG = 300;   // stop to stop (~150 each side) - MEASURE if different

    @Override
    public void runOpMode() {
        TurretAutoAim turret = new TurretAutoAim(hardwareMap);

        boolean autoAim = false;
        boolean rev1 = TurretAutoAim.SERVO_1_REVERSED, rev2 = TurretAutoAim.SERVO_2_REVERSED;
        double calPower = 0.4;
        double measuredDegPerSec = 0;
        long sweepStartNanos = 0;
        boolean sweeping = false;
        double lastSweepSec = 0;

        // gamepad 1 edges
        boolean pX = false, pB = false, pY = false, pRB = false, pLB = false, pUp = false, pDown = false, pShare = false;
        // gamepad 2 edges
        boolean pSq = false, p2Up = false, p2R2 = false;
        String autoCalResult = "-";
        boolean p2Sq = false, p2Tri = false, p2RB = false, p2LB = false, p2Share = false;

        telemetry.addLine("T16 ready. Turret straight ahead. GP2 = calibration, GP1 = aiming.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            turret.updateVision();

            // ================= GAMEPAD 2: CALIBRATION =================
            if (gamepad2.x && !p2Sq)  { rev1 = !rev1; turret.setReversed(rev1, rev2); }
            if (gamepad2.y && !p2Tri) { rev2 = !rev2; turret.setReversed(rev1, rev2); }
            if (gamepad2.right_bumper && !p2RB) calPower = Math.min(1.0, calPower + 0.1);
            if (gamepad2.left_bumper && !p2LB)  calPower = Math.max(0.1, calPower - 0.1);
            if (gamepad2.back && !p2Share && measuredDegPerSec > 0) {
                TurretAutoAim.DEG_PER_SEC_AT_FULL = measuredDegPerSec;
            }
            p2Sq = gamepad2.x; p2Tri = gamepad2.y;
            p2RB = gamepad2.right_bumper; p2LB = gamepad2.left_bumper; p2Share = gamepad2.back;

            // speed sweep timing (GP2 D-pad left)
            if (gamepad2.dpad_left && !sweeping) { sweeping = true; sweepStartNanos = System.nanoTime(); }
            if (!gamepad2.dpad_left && sweeping) {
                sweeping = false;
                lastSweepSec = (System.nanoTime() - sweepStartNanos) / 1e9;
                if (lastSweepSec > 0.2) measuredDegPerSec = TURRET_RANGE_DEG / (lastSweepSec * calPower);
            }

            boolean calibrating = gamepad2.a || gamepad2.b || gamepad2.dpad_left || gamepad2.dpad_right;

            // ================= GAMEPAD 1: AIMING =================
            if (gamepad1.a && !pX) autoAim = !autoAim;
            if (gamepad1.b && !pB) autoAim = false;
            if (gamepad1.y && !pY) turret.setTarget(turret.getTarget().next());
            if (gamepad1.right_bumper && !pRB) TurretAutoAim.AIM_KV += 0.25;
            if (gamepad1.left_bumper && !pLB)  TurretAutoAim.AIM_KV = Math.max(0.25, TurretAutoAim.AIM_KV - 0.25);
            if (gamepad1.dpad_up && !pUp)      TurretAutoAim.MIN_POWER += 0.01;
            if (gamepad1.dpad_down && !pDown)  TurretAutoAim.MIN_POWER = Math.max(0, TurretAutoAim.MIN_POWER - 0.01);
            if (gamepad1.back && !pShare)      turret.zero();
            if (gamepad1.x && !pSq)            TurretAutoAim.INVERT_AIM = !TurretAutoAim.INVERT_AIM;
            if (gamepad2.dpad_up && !p2Up)     TurretAutoAim.LAG_COMP = !TurretAutoAim.LAG_COMP;
            pSq = gamepad1.x; p2Up = gamepad2.dpad_up;

            // ----- GP2 R2: auto speed calibration with the camera -----
            boolean r2 = gamepad2.right_trigger > 0.5;
            if (r2 && !p2R2) {
                autoCalResult = autoCalibrateSpeed(turret);
                autoAim = false;
            }
            p2R2 = r2;
            pX = gamepad1.a; pB = gamepad1.b; pY = gamepad1.y;
            pRB = gamepad1.right_bumper; pLB = gamepad1.left_bumper;
            pUp = gamepad1.dpad_up; pDown = gamepad1.dpad_down; pShare = gamepad1.back;

            // ================= DRIVE TURRET =================
            String mode;
            if (calibrating) {
                autoAim = false;
                if (gamepad2.a)               { turret.setRawServoPowers(calPower, 0);  mode = "CAL: servo 1 only (+) -> LEFT?"; }
                else if (gamepad2.b)          { turret.setRawServoPowers(0, calPower);  mode = "CAL: servo 2 only (+) -> LEFT?"; }
                else if (gamepad2.dpad_left)  { turret.setRawServoPowers(calPower, calPower);   mode = "CAL: both (+) -> LEFT?  timing..."; }
                else                          { turret.setRawServoPowers(-calPower, -calPower); mode = "CAL: both (-) -> RIGHT?"; }
            } else if (gamepad1.dpad_left)  { turret.setPower(MANUAL_POWER);  mode = "MANUAL LEFT"; }
            else if (gamepad1.dpad_right)   { turret.setPower(-MANUAL_POWER); mode = "MANUAL RIGHT"; }
            else if (autoAim) {
                boolean aimed = turret.aim();
                mode = !turret.hasTarget() ? "AUTO - no tag" : aimed ? "AUTO - LOCKED" : "AUTO - aiming";
            } else { turret.stop(); mode = "off"; }
            if (turret.atLimit()) mode += "  [AT LIMIT]";
            if (autoAim && turret.isOutOfRange()) mode += "  >> target past the turret limit";

            // ================= TELEMETRY =================
            telemetry.addData("Mode", mode);
            telemetry.addData("Servos", turret.servoDebug());
            telemetry.addData("Gamepad 2 connected?", gamepad2.a || gamepad2.b || gamepad2.x || gamepad2.y
                    || gamepad2.dpad_left || gamepad2.dpad_right ? "YES (button seen)" : "press a GP2 button to check");
            telemetry.addData("Turret angle (est)", "%.0f deg", turret.getAngleDeg());
            telemetry.addData("Target", turret.getTarget());
            telemetry.addData("Tag seen", turret.hasTarget() ? turret.getTargetName() : "none");
            telemetry.addData("Camera sees tag", "%.1f deg %s of image centre",
                    Math.abs(turret.getRawCameraYawDeg()), turret.getRawCameraYawDeg() > 0 ? "LEFT" : "RIGHT");
            telemetry.addData("Aim error used", "%.1f deg -> turret turns %s", turret.getYawDeg(),
                    turret.getYawDeg() > 0 ? "LEFT" : "RIGHT");
            telemetry.addData("Invert aim (GP1 Square)", TurretAutoAim.INVERT_AIM);
            telemetry.addData("Lag comp (GP2 D-pad Up)", TurretAutoAim.LAG_COMP);
            telemetry.addData("Camera FPS", "%.0f  | exposure: %s", turret.getFps(), turret.getExposureStatus());
            telemetry.addLine("--- calibration (GP2) ---");
            telemetry.addData("Cal power (R1/L1)", "%.1f", calPower);
            telemetry.addData("Servo 1 reversed (Square)", rev1);
            telemetry.addData("Servo 2 reversed (Triangle)", rev2);
            telemetry.addData("Last sweep", sweeping ? String.format("timing... %.2f s",
                    (System.nanoTime() - sweepStartNanos) / 1e9) : String.format("%.2f s", lastSweepSec));
            telemetry.addData("Auto speed cal (GP2 R2)", autoCalResult);
            telemetry.addData("Measured deg/sec @ full", measuredDegPerSec > 0 ? String.format("%.0f (Share = use)", measuredDegPerSec) : "-");
            telemetry.addLine("--- COPY INTO CODE (TurretAutoAim.java) ---");
            telemetry.addData("SERVO_1_REVERSED", rev1);
            telemetry.addData("SERVO_2_REVERSED", rev2);
            telemetry.addData("DEG_PER_SEC_AT_FULL", "%.0f", TurretAutoAim.DEG_PER_SEC_AT_FULL);
            telemetry.addData("AIM_KV / MIN_POWER", "%.2f / %.2f", TurretAutoAim.AIM_KV, TurretAutoAim.MIN_POWER);
            telemetry.addData("INVERT_AIM / LAG_COMP", "%s / %s", TurretAutoAim.INVERT_AIM, TurretAutoAim.LAG_COMP);
            telemetry.update();
        }
        turret.close();
    }

    // ======================================================================================
    // AUTO SPEED CALIBRATION: the camera measures how far the turret really turns.
    // ======================================================================================
    static final double CAL_POWER = 0.25;
    static final long CAL_PULSE_MS = 350;
    static final long CAL_SETTLE_MS = 400;

    /** Turn the turret a little left then right, measure with the camera. Returns a status string. */
    String autoCalibrateSpeed(TurretAutoAim turret) {
        double[] results = new double[2];
        double[] powers = {CAL_POWER, -CAL_POWER};
        for (int i = 0; i < 2; i++) {
            Double before = settledYaw(turret);
            if (before == null) return "FAILED: no tag in view (point the camera at a tag)";
            long t0 = System.nanoTime();
            turret.setRawServoPowers(powers[i], powers[i]);
            while (opModeIsActive() && (System.nanoTime() - t0) / 1e6 < CAL_PULSE_MS) turret.updateVision();
            double pulseSec = (System.nanoTime() - t0) / 1e9;
            turret.setRawServoPowers(0, 0);
            Double after = settledYaw(turret);
            if (after == null) return "FAILED: lost the tag (start with it nearer the centre)";
            // turret turning LEFT makes the tag slide RIGHT in the picture (raw yaw goes down)
            double movedDeg = Math.abs(before - after);
            results[i] = movedDeg / (pulseSec * CAL_POWER);
        }
        double avg = (results[0] + results[1]) / 2.0;
        if (avg < 20 || avg > 2000) return String.format("FAILED: odd result %.0f deg/s, try again", avg);
        TurretAutoAim.DEG_PER_SEC_AT_FULL = avg;
        TurretAutoAim.LAG_COMP = true;   // now accurate enough to use
        return String.format("OK: %.0f deg/s (L %.0f, R %.0f) - lag comp ON", avg, results[0], results[1]);
    }

    /** Wait for the turret to stop, then average a few fresh camera readings. null = no tag. */
    Double settledYaw(TurretAutoAim turret) {
        long t0 = System.nanoTime();
        while (opModeIsActive() && (System.nanoTime() - t0) / 1e6 < CAL_SETTLE_MS) turret.updateVision();
        double sum = 0; int n = 0;
        long t1 = System.nanoTime();
        while (opModeIsActive() && n < 4 && (System.nanoTime() - t1) / 1e6 < 1000) {
            double before = turret.getRawCameraYawDeg();
            turret.updateVision();
            if (turret.hasTarget() && turret.getRawCameraYawDeg() != before) { sum += turret.getRawCameraYawDeg(); n++; }
        }
        return n == 0 ? null : sum / n;
    }
}
