package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.Odometry;
import org.firstinspires.ftc.teamcode.subsystems.TurretAutoAim;

/*
 * Apex Robotics #36674 - TeleOp with ODOMETRY (Pinpoint) TURRET AIM
 * Same as "Apex One-Controller TeleOp" + the turret auto-aims at the goal using the Pinpoint.
 * No camera is used here (so it can be compared against the camera aim in T16).
 *
 * ===== HOW TO START =====
 *   1. Before INIT: put the robot down with the TURRET STRAIGHT AHEAD and the
 *      shooter (= whole robot) POINTED AT THE GOAL. Measure the distance to the goal and set
 *      START_GOAL_DISTANCE_IN below (or adjust it live with gamepad 2 Square/Circle).
 *   2. INIT with the robot still (the Pinpoint zeros + calibrates). Press Play.
 *   From then on the goal is at (distance, 0) and the turret keeps pointing at it while you
 *   drive and turn. If it drifts: drive back to a spot facing the goal, turret straight,
 *   and press SHARE (re-align).
 *
 * ===== TURRET (gamepad 1) =====
 *     Square              = turret auto-aim ON / OFF (starts ON)
 *     D-pad Left / Right  = aim trim: nudge the aim 1 deg left / right (auto-aim ON)
 *                           manual turn (hold) when auto-aim is OFF
 *     Share               = RE-ALIGN: robot facing the goal + turret straight -> reset pose & turret
 *
 * ===== GAMEPAD 2 extra =====
 *     Square / Circle     = goal distance +6 in / -6 in
 *
 *   DRIVE
 *     Left stick        = drive forward/back + strafe
 *     Right stick X     = turn
 *     Triangle          = slow mode on/off (for lining up shots)
 *
 *   SHOOTER  (same FF + P as Shoot 4 Auto: 2350 RPM, kV 0.000373, kP 0.00030)
 *     Cross (X)         = spin up / spin down
 *     D-pad Up / Down   = RPM +50 / -50 (on-the-fly adjust; starts at 2350)
 *     Controller rumbles once when the flywheel reaches speed
 *
 *   INTAKE   (toggle)   R2 = in on/off         L2 = out on/off
 *                       (press once = on, press again = off; pressing the other one switches direction)
 *   TRANSFER (hold)     R1 = forward (feed)    L1 = backward
 *
 *   Circle              = STOP shooter, intake and transfer
 *
 * GAMEPAD 2 = SETTINGS (adjust live while gamepad 1 drives)
 *     D-pad Up / Down     = shooter RPM +50 / -50
 *     R1 / L1             = transfer speed +5% / -5%
 *     R2 / L2 (press)     = intake speed  +5% / -5%
 *     D-pad Right / Left  = slow-mode drive speed +5% / -5%
 *     Triangle / Cross    = kP up / down (fine tune shooter recovery)
 *     Share               = reset everything to defaults
 */
@TeleOp(name = "Apex TeleOp + Odo Turret", group = "Comp")
public class ApexOdoTurretTeleOp extends LinearOpMode {

    // ---------- ODOMETRY TURRET AIM ----------
    /** Distance from the robot's start spot to the goal, inches (robot starts pointed at it). MEASURE. */
    static final double START_GOAL_DISTANCE_IN = 72;
    /** Turret pivot position relative to the robot centre (Pinpoint origin), inches. 0 = centred. */
    static final double TURRET_FWD_IN = 0;
    static final double TURRET_LEFT_IN = 0;
    static final double TRIM_STEP_DEG = 1.0;
    static final double TURRET_MANUAL_POWER = 0.4;

    // ---------- SHOOTER: SAME VALUES AS Shoot4Auto ----------
    static final double DEFAULT_RPM = 2350;
    static final double KV = 0.000373;
    static final double KP = 0.00030;
    static final double FILTER = 0.6;
    static final double RPM_STEP = 50;
    static final double RPM_TOLERANCE = 60;    // "at speed" window, same as auto
    static final double MAX_RPM = RobotConstants.Shoot.MAX_FLYWHEEL_RPM;

    // ---------- TRANSFER / DRIVE ----------
    static final double DEFAULT_TRANSFER = 1.0;   // + = toward flywheel, same as auto
    static final double DEFAULT_INTAKE   = Intake.MAIN_POWER;
    static final double DEFAULT_SLOW     = 0.4;
    static final double PCT_STEP = 0.05;
    static final double KP_STEP  = 0.00005;

    MecanumDrive drive;
    Intake intake;
    DcMotorEx flywheel, flywheel2;
    DcMotor transfer;
    VoltageSensor battery;

    double targetRPM = DEFAULT_RPM;
    double transferPowerSetting = DEFAULT_TRANSFER;
    double intakePowerSetting = DEFAULT_INTAKE;
    double slowScale = DEFAULT_SLOW;
    double kP = KP;
    double goalDistanceIn = START_GOAL_DISTANCE_IN;
    boolean g2Up, g2Down, g2Left, g2Right, g2RB, g2LB, g2RT, g2LT, g2Tri, g2Cross, g2Share;
    double filteredRPM = 0;
    boolean shooterOn = false, slowMode = false, rumbled = false;
    int intakeMode = 0;   // 1 = in, -1 = out, 0 = off
    boolean pCross, pCircle, pTriangle, pUp, pDown, pR2, pL2;

    Odometry odo;
    TurretAutoAim turret;
    double goalX = START_GOAL_DISTANCE_IN, goalY = 0;
    double aimTrimDeg = 0;
    boolean turretAuto = true;
    boolean pSquare, pShare, pLeft, pRight, g2Square, g2Circle;

    @Override
    public void runOpMode() {
        drive  = new MecanumDrive(hardwareMap);
        intake = new Intake(hardwareMap);
        odo    = new Odometry(hardwareMap);          // zeros pose + calibrates IMU: keep the robot STILL
        turret = new TurretAutoAim(hardwareMap, false);   // servos only, no camera
        turret.zero();

        boolean rev = RobotConstants.Shoot.REVERSE_FLYWHEEL;
        flywheel = hardwareMap.get(DcMotorEx.class, RobotConstants.Names.FLYWHEEL);
        flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // encoder still reads
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setDirection(rev ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

        flywheel2 = hardwareMap.get(DcMotorEx.class, RobotConstants.Names.FLYWHEEL_2);
        flywheel2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel2.setDirection(rev ? DcMotorSimple.Direction.FORWARD : DcMotorSimple.Direction.REVERSE);

        transfer = hardwareMap.get(DcMotor.class, RobotConstants.Names.FEEDER);
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        battery = hardwareMap.voltageSensor.iterator().next();

        telemetry.addLine("Apex TeleOp ready - one controller. Press START.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            odo.update();   // read the Pinpoint ONCE per loop

            // ================= TURRET: ODOMETRY AIM =================
            if (gamepad1.x && !pSquare) turretAuto = !turretAuto;
            if (gamepad1.back && !pShare) {
                // re-align: robot pointed at the goal, turret straight -> reset everything
                odo.setPose(0, 0, 0);
                turret.zero();
                aimTrimDeg = 0;
                gamepad1.rumble(200);
            }
            if (gamepad2.x && !g2Square) goalDistanceIn += 6;
            if (gamepad2.b && !g2Circle) goalDistanceIn = Math.max(12, goalDistanceIn - 6);
            goalX = goalDistanceIn;   // goal is straight ahead of the start/align spot

            // turret pivot position on the field
            double h = odo.getHeadingRad();
            double tx = odo.getX() + TURRET_FWD_IN * Math.cos(h) - TURRET_LEFT_IN * Math.sin(h);
            double ty = odo.getY() + TURRET_FWD_IN * Math.sin(h) + TURRET_LEFT_IN * Math.cos(h);
            // angle to the goal on the field, minus robot heading = turret angle (+ = LEFT)
            double fieldAngleDeg = Math.toDegrees(Math.atan2(goalY - ty, goalX - tx));
            double turretTargetDeg = wrapDeg(fieldAngleDeg - Math.toDegrees(h)) + aimTrimDeg;
            double goalDist = Math.hypot(goalX - tx, goalY - ty);

            boolean turretAimed = false;
            if (turretAuto) {
                if (gamepad1.dpad_left && !pLeft)   aimTrimDeg += TRIM_STEP_DEG;
                if (gamepad1.dpad_right && !pRight) aimTrimDeg -= TRIM_STEP_DEG;
                turretAimed = turret.aimAtAngle(turretTargetDeg);
            } else if (gamepad1.dpad_left) {
                turret.setPower(TURRET_MANUAL_POWER);
            } else if (gamepad1.dpad_right) {
                turret.setPower(-TURRET_MANUAL_POWER);
            } else {
                turret.stop();
            }
            pSquare = gamepad1.x; pShare = gamepad1.back;
            pLeft = gamepad1.dpad_left; pRight = gamepad1.dpad_right;
            g2Square = gamepad2.x; g2Circle = gamepad2.b;

            // ================= DRIVE =================
            if (gamepad1.y && !pTriangle) slowMode = !slowMode;
            // ================= GAMEPAD 2: SETTINGS =================
            boolean rt2 = gamepad2.right_trigger > 0.5, lt2 = gamepad2.left_trigger > 0.5;
            if (gamepad2.dpad_up && !g2Up)       targetRPM = Math.min(MAX_RPM, targetRPM + RPM_STEP);
            if (gamepad2.dpad_down && !g2Down)   targetRPM = Math.max(0, targetRPM - RPM_STEP);
            if (gamepad2.right_bumper && !g2RB)  transferPowerSetting = clip(transferPowerSetting + PCT_STEP);
            if (gamepad2.left_bumper && !g2LB)   transferPowerSetting = clip(transferPowerSetting - PCT_STEP);
            if (rt2 && !g2RT)                    intakePowerSetting = clip(intakePowerSetting + PCT_STEP);
            if (lt2 && !g2LT)                    intakePowerSetting = clip(intakePowerSetting - PCT_STEP);
            if (gamepad2.dpad_right && !g2Right) slowScale = Math.max(0.1, clip(slowScale + PCT_STEP));
            if (gamepad2.dpad_left && !g2Left)   slowScale = Math.max(0.1, clip(slowScale - PCT_STEP));
            if (gamepad2.y && !g2Tri)            kP += KP_STEP;
            if (gamepad2.a && !g2Cross)          kP = Math.max(0, kP - KP_STEP);
            if (gamepad2.back && !g2Share) {
                targetRPM = DEFAULT_RPM; transferPowerSetting = DEFAULT_TRANSFER;
                intakePowerSetting = DEFAULT_INTAKE; slowScale = DEFAULT_SLOW; kP = KP;
            }
            Intake.MAIN_POWER = intakePowerSetting;   // Intake reads this every in()/out() call
            g2Up = gamepad2.dpad_up; g2Down = gamepad2.dpad_down;
            g2Left = gamepad2.dpad_left; g2Right = gamepad2.dpad_right;
            g2RB = gamepad2.right_bumper; g2LB = gamepad2.left_bumper; g2RT = rt2; g2LT = lt2;
            g2Tri = gamepad2.y; g2Cross = gamepad2.a; g2Share = gamepad2.back;

            double scale = slowMode ? slowScale : 1.0;

            double forward = MecanumDrive.shapeStick(-gamepad1.left_stick_y) * scale;
            double strafeL = MecanumDrive.shapeStick(-gamepad1.left_stick_x) * scale;
            double turnCCW = MecanumDrive.shapeStick(-gamepad1.right_stick_x) * scale;
            drive.driveRobotCentric(forward, strafeL, turnCCW);

            // ================= SHOOTER =================
            if (gamepad1.a && !pCross) { shooterOn = !shooterOn; rumbled = false; }
            if (gamepad1.dpad_up && !pUp)     targetRPM = Math.min(MAX_RPM, targetRPM + RPM_STEP);
            if (gamepad1.dpad_down && !pDown) targetRPM = Math.max(0, targetRPM - RPM_STEP);

            // ================= STOP ALL =================
            if (gamepad1.b && !pCircle) { shooterOn = false; rumbled = false; intakeMode = 0; }

            double rawRPM = flywheel.getVelocity() / RobotConstants.Shoot.FLYWHEEL_TICKS_PER_REV * 60.0;
            filteredRPM = FILTER * filteredRPM + (1 - FILTER) * rawRPM;

            double shooterPower = 0;
            if (shooterOn && targetRPM > 0) {
                double ff = KV * targetRPM * (12.0 / battery.getVoltage());
                shooterPower = Math.max(0, Math.min(1, ff + kP * (targetRPM - filteredRPM)));
            }
            flywheel.setPower(shooterPower);
            flywheel2.setPower(shooterPower);   // same power -> motors never fight

            boolean atSpeed = shooterOn && Math.abs(targetRPM - filteredRPM) < RPM_TOLERANCE;
            if (atSpeed && !rumbled) { gamepad1.rumble(250); rumbled = true; }

            // ================= INTAKE (toggle) =================
            boolean r2 = gamepad1.right_trigger > 0.3;
            boolean l2 = gamepad1.left_trigger > 0.3;
            if (r2 && !pR2) intakeMode = (intakeMode == 1)  ? 0 : 1;
            if (l2 && !pL2) intakeMode = (intakeMode == -1) ? 0 : -1;
            if (intakeMode == 1)       intake.in();
            else if (intakeMode == -1) intake.out();
            else                       intake.stop();

            boolean circleHeld = gamepad1.b;

            // ================= TRANSFER (hold) =================
            double transferPower = 0;
            if (!circleHeld && gamepad1.right_bumper)     transferPower = transferPowerSetting;
            else if (!circleHeld && gamepad1.left_bumper) transferPower = -transferPowerSetting;
            transfer.setPower(transferPower);

            pCross = gamepad1.a; pCircle = gamepad1.b; pTriangle = gamepad1.y;
            pUp = gamepad1.dpad_up; pDown = gamepad1.dpad_down;
            pR2 = r2; pL2 = l2;

            // ================= TELEMETRY =================
            telemetry.addLine("--- ODO TURRET ---");
            telemetry.addData("Turret", !turretAuto ? "MANUAL (Square = auto)"
                    : turret.angleOutOfRange() ? "AT LIMIT >> TURN ROBOT toward goal"
                    : turretAimed ? "AIMED" : "aiming...");
            telemetry.addData("Turret target / est", "%.1f / %.1f deg", turretTargetDeg, turret.getAngleDeg());
            telemetry.addData("Aim trim (D-pad L/R)", "%.0f deg", aimTrimDeg);
            telemetry.addData("Robot X / Y / heading", "%.1f / %.1f in / %.1f deg",
                    odo.getX(), odo.getY(), odo.getHeadingDeg());
            telemetry.addData("Goal distance now", "%.0f in  (start %.0f, GP2 Sq/Circle)", goalDist, goalDistanceIn);
            telemetry.addData("Pinpoint", odo.getStatusText());
            telemetry.addData("SHOOTER", shooterOn ? (atSpeed ? "READY - shoot!" : "spinning up...") : "off");
            telemetry.addData("Target RPM", "%.0f", targetRPM);
            telemetry.addData("Actual RPM", "%.0f", filteredRPM);
            telemetry.addData("Intake", intakeMode == 1 ? "IN" : intakeMode == -1 ? "OUT" : "off");
            telemetry.addData("Transfer", transferPower > 0 ? "FORWARD"
                    : transferPower < 0 ? "BACKWARD" : "off");
            telemetry.addData("Drive", slowMode ? "SLOW" : "full speed");
            telemetry.addData("Battery", "%.2f V", battery.getVoltage());
            telemetry.addLine("--- GP2 settings ---");
            telemetry.addData("Transfer speed", "%.0f%%", transferPowerSetting * 100);
            telemetry.addData("Intake speed", "%.0f%%", intakePowerSetting * 100);
            telemetry.addData("Slow mode speed", "%.0f%%", slowScale * 100);
            telemetry.addData("kP", "%.5f", kP);
            telemetry.update();
        }

        Intake.MAIN_POWER = DEFAULT_INTAKE;   // don't carry a changed value into the next OpMode
        turret.close();
        drive.stop();
        intake.stop();
        transfer.setPower(0);
        flywheel.setPower(0);
        flywheel2.setPower(0);
    }

    static double clip(double v) { return Math.max(0, Math.min(1, v)); }

    static double wrapDeg(double a) {
        while (a > 180) a -= 360;
        while (a < -180) a += 360;
        return a;
    }
}
