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
import org.firstinspires.ftc.teamcode.subsystems.TurretAutoAim;

/*
 * Apex Robotics #36674 - TeleOp with SMART TURRET (camera aim + scan)
 * Same driving / shooter / intake / transfer controls as "Apex One-Controller TeleOp", PLUS:
 *
 * TURRET
 *   - Tag visible     -> CAMERA aims at it (same as T16).
 *   - Tag lost        -> after a short pause the turret SCANS left/right (starting toward the side
 *                        the tag was last seen) until the camera finds it again.
 *   - Goal went PAST a limit (~+/-150 deg) -> FLIP: spin the long way around to the other side,
 *                        where the goal comes back into view as the robot keeps turning.
 *   - Share           -> HOME: turret goes to 0 deg (straight ahead) and stays there.
 *                        Press Share again (or Square) to go back to auto-aim.
 *   Before INIT: TURRET STRAIGHT AHEAD (that is 0 deg). Do the T16 speed calibration first
 *   (GP2 R2 in T16) so the turret knows its own speed.
 *
 * ===== TURRET (gamepad 1) =====
 *     Square              = auto-aim ON / OFF (OFF = manual with D-pad Left/Right)
 *     Share               = HOME to 0 deg  (press again to resume auto-aim)
 *     D-pad Left / Right  = auto: aim trim 1 deg left / right | manual: turn (hold)
 *     Options             = target: ANY -> RED goal -> BLUE goal
 * ===== GAMEPAD 2 extra =====
 *     Square              = RE-ZERO: press when the turret is physically straight ahead
 *     Circle              = scanning ON / OFF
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
@TeleOp(name = "Apex TeleOp + Smart Turret", group = "Comp")
public class ApexSmartTurretTeleOp extends LinearOpMode {

    static final double TRIM_STEP_DEG = 1.0;
    static final double TURRET_MANUAL_POWER = 0.4;
    enum TurretMode { AUTO, HOME, MANUAL }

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
    boolean g2Up, g2Down, g2Left, g2Right, g2RB, g2LB, g2RT, g2LT, g2Tri, g2Cross, g2Share;
    double filteredRPM = 0;
    boolean shooterOn = false, slowMode = false, rumbled = false;
    int intakeMode = 0;   // 1 = in, -1 = out, 0 = off
    boolean pCross, pCircle, pTriangle, pUp, pDown, pR2, pL2;

    TurretAutoAim turret;
    TurretMode turretMode = TurretMode.AUTO;
    boolean scanEnabled = true;
    boolean pSquare, pShare, pLeft, pRight, pOptions, g2Square, g2Circle;

    @Override
    public void runOpMode() {
        drive  = new MecanumDrive(hardwareMap);
        intake = new Intake(hardwareMap);
        turret = new TurretAutoAim(hardwareMap, true);   // servos + Arducam
        turret.zero();                                    // turret must be straight ahead at INIT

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
            turret.updateVision();

            // ================= TURRET =================
            if (gamepad1.x && !pSquare) turretMode = (turretMode == TurretMode.MANUAL) ? TurretMode.AUTO : TurretMode.MANUAL;
            if (gamepad1.back && !pShare) turretMode = (turretMode == TurretMode.HOME) ? TurretMode.AUTO : TurretMode.HOME;
            if (gamepad1.start && !pOptions) turret.setTarget(turret.getTarget().next());
            if (gamepad2.x && !g2Square) { turret.zero(); gamepad2.rumble(200); }
            if (gamepad2.b && !g2Circle) scanEnabled = !scanEnabled;

            String turretStatus;
            switch (turretMode) {
                case HOME: {
                    boolean there = turret.aimAtAngle(0);
                    turretStatus = there ? "HOME (0 deg) - Share = back to auto" : "going HOME to 0 deg...";
                    break;
                }
                case MANUAL: {
                    if (gamepad1.dpad_left)       turret.setPower(TURRET_MANUAL_POWER);
                    else if (gamepad1.dpad_right) turret.setPower(-TURRET_MANUAL_POWER);
                    else                          turret.stop();
                    turretStatus = "MANUAL (Square = auto)";
                    break;
                }
                default: {   // AUTO
                    if (gamepad1.dpad_left && !pLeft)   TurretAutoAim.AIM_OFFSET_DEG += TRIM_STEP_DEG;
                    if (gamepad1.dpad_right && !pRight) TurretAutoAim.AIM_OFFSET_DEG -= TRIM_STEP_DEG;
                    if (turret.hasTarget()) {
                        boolean locked = turret.aim();
                        turretStatus = locked ? "LOCKED" : "aiming...";
                        if (turret.isOutOfRange()) turretStatus += " >> at limit (will flip if it keeps going)";
                    } else if (scanEnabled) {
                        TurretAutoAim.SearchState st = turret.searchStep();
                        if (st == TurretAutoAim.SearchState.FLIPPING)
                            turretStatus = "FLIP: goal went past the limit, spinning the long way";
                        else if (st == TurretAutoAim.SearchState.SCANNING)
                            turretStatus = "SCANNING " + (turret.getScanDir() > 0 ? "<< left" : "right >>");
                        else turretStatus = "tag lost - waiting...";
                    } else {
                        turret.stop();
                        turretStatus = "no tag (scan OFF - GP2 Circle)";
                    }
                }
            }
            pSquare = gamepad1.x; pShare = gamepad1.back; pOptions = gamepad1.start;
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
            telemetry.addLine("--- TURRET ---");
            telemetry.addData("Turret", turretStatus);
            telemetry.addData("Target (Options)", "%s | seen: %s", turret.getTarget(),
                    turret.hasTarget() ? turret.getTargetName() : "none");
            telemetry.addData("Turret angle (est)", "%.0f deg | trim %.0f", turret.getAngleDeg(), TurretAutoAim.AIM_OFFSET_DEG);
            telemetry.addData("Camera", "%.0f FPS | speed cal %.0f deg/s | scan %s",
                    turret.getFps(), TurretAutoAim.DEG_PER_SEC_AT_FULL, scanEnabled ? "ON" : "OFF");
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
}
