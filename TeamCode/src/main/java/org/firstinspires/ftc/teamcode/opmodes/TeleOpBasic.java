package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.Feeder;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

/**
 * Match TeleOp for the robot as it is today: drivetrain, intake, transfer, flywheel.
 * No turret / camera / ball sorter (those belong to TeleOpMain).
 *
 * <p>Gamepad 1 drives (robot-centric, left trigger = slow). Gamepad 2 runs the mechanisms with the
 * SAME buttons as T17, and the drivers' chosen shooting style: ONE CLICK.
 *
 * <h2>Gamepad 2</h2>
 * <ul>
 *   <li>A / Cross: flywheel on/off. The controller buzzes when it is READY.</li>
 *   <li>RT / R2 tap: ONE CLICK -- waits for READY, then fires every ball (up to
 *       {@code Feed.VOLLEY_BALLS}) non-stop and stops by itself. Tap again to cancel.</li>
 *   <li>Y / Triangle: intake in, on/off. X / Square (hold): intake out.</li>
 *   <li>RB / LB (hold): transfer up / down by hand.</li>
 *   <li>D-pad up / down: flywheel speed +/- 50 rpm.</li>
 *   <li>B / Circle: stop flywheel, intake, transfer.</li>
 * </ul>
 * Uses the same Shooter (both flywheel motors, the team's FF+P) and Feeder (intake + transfer
 * together) that were proven in T17.
 */
@TeleOp(name = "TeleOp Basic", group = "Match")
public class TeleOpBasic extends OpMode {

  private static final double RPM_STEP = 50;

  // ---- Hardware ----
  private DcMotorEx frontLeft, frontRight, backLeft, backRight;
  private Shooter shooter;
  private Feeder feeder;

  // ---- State ----
  private double targetRpm = Math.min(RobotConstants.Shoot.DEFAULT_RPM,
      RobotConstants.Shoot.MAX_FLYWHEEL_RPM);
  private boolean flywheelOn = false;
  private boolean wasReady = false;
  private boolean intakeOn = false;
  private boolean rtHeld = false;   // with hysteresis, so a trigger flicker is not a second tap
  private boolean aWas, bWas, yWas, upWas, downWas;
  private String note = "";

  @Override
  public void init() {
    // ---- Drivetrain (directions verified with TeleOpDriveOnly) ----
    frontLeft  = initDrive(RobotConstants.Names.FRONT_LEFT,  RobotConstants.Drive.REVERSE_FRONT_LEFT);
    frontRight = initDrive(RobotConstants.Names.FRONT_RIGHT, RobotConstants.Drive.REVERSE_FRONT_RIGHT);
    backLeft   = initDrive(RobotConstants.Names.BACK_LEFT,   RobotConstants.Drive.REVERSE_BACK_LEFT);
    backRight  = initDrive(RobotConstants.Names.BACK_RIGHT,  RobotConstants.Drive.REVERSE_BACK_RIGHT);

    // ---- Shooter + feeder (same code as T17) ----
    shooter = new Shooter(hardwareMap);
    feeder = new Feeder(hardwareMap, shooter);

    telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
    telemetry.setMsTransmissionInterval(50);
    telemetry.addLine("Ready. GP1 drives, GP2 runs intake / transfer / shooter.");
    if (!feeder.hasIntake()) telemetry.addLine("!! No 'intakemain' in the config: transfer only.");
    telemetry.update();
  }

  private DcMotorEx initDrive(String name, boolean reversed) {
    DcMotorEx m = hardwareMap.get(DcMotorEx.class, name);
    m.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
    m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    return m;
  }

  private double deadband(double v) {
    return Math.abs(v) < RobotConstants.Drive.STICK_DEADBAND ? 0 : v;
  }

  @Override
  public void loop() {
    // ================= GAMEPAD 1: DRIVE (robot-centric) =================
    double axial   = deadband(-gamepad1.left_stick_y);  // forward is positive
    double lateral = deadband(gamepad1.left_stick_x);   // right is positive
    double yaw     = deadband(gamepad1.right_stick_x);  // clockwise is positive

    double scale = gamepad1.left_trigger > 0.5 ? RobotConstants.Drive.SLOW_MODE_SCALE : 1.0;

    double fl = axial + lateral + yaw;
    double fr = axial - lateral - yaw;
    double bl = axial - lateral + yaw;
    double br = axial + lateral - yaw;

    double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
        Math.max(Math.abs(bl), Math.abs(br))));
    frontLeft.setPower(fl / max * scale);
    frontRight.setPower(fr / max * scale);
    backLeft.setPower(bl / max * scale);
    backRight.setPower(br / max * scale);

    // ================= GAMEPAD 2: MECHANISMS =================
    shooter.update();   // once per loop: reads the speed, sets the power

    // ---- A: flywheel on/off ----
    if (gamepad2.a && !aWas) {
      flywheelOn = !flywheelOn;
      if (!flywheelOn) { shooter.idle(); feeder.cancelQueued(); }
      note = "";
    }
    aWas = gamepad2.a;

    // ---- D-pad up/down: speed ----
    if (gamepad2.dpad_up && !upWas)
      targetRpm = Math.min(RobotConstants.Shoot.MAX_FLYWHEEL_RPM, targetRpm + RPM_STEP);
    upWas = gamepad2.dpad_up;
    if (gamepad2.dpad_down && !downWas) targetRpm = Math.max(1000, targetRpm - RPM_STEP);
    downWas = gamepad2.dpad_down;

    if (flywheelOn) shooter.setTargetRpm(targetRpm);
    boolean ready = flywheelOn && shooter.isAtSpeed();
    if (ready && !wasReady) gamepad2.rumble(250);   // buzz the operator when READY
    wasReady = ready;

    // ---- RT: ONE CLICK shoot ----
    boolean rtPressed = false;
    if (!rtHeld && gamepad2.right_trigger > 0.5) { rtHeld = true; rtPressed = true; }
    else if (rtHeld && gamepad2.right_trigger < 0.2) rtHeld = false;

    if (rtPressed) {
      if (!flywheelOn) {
        note = "Flywheel is OFF. Press A first.";
      } else if (feeder.isVolleyActive()) {
        feeder.cancelQueued();
        note = "Shooting cancelled.";
      } else {
        feeder.startVolley(RobotConstants.Feed.VOLLEY_BALLS);
        note = "";
      }
    }

    // ---- B: stop everything ----
    if (gamepad2.b && !bWas) {
      flywheelOn = false;
      intakeOn = false;
      shooter.idle();
      feeder.cancelQueued();
      note = "Stopped everything.";
    }
    bWas = gamepad2.b;

    // ---- Transfer by hand: hold RB up, hold LB down ----
    if (gamepad2.right_bumper)     feeder.manualTransfer(RobotConstants.Feed.TRANSFER_POWER);
    else if (gamepad2.left_bumper) feeder.manualTransfer(-RobotConstants.Feed.TRANSFER_POWER);
    else                           feeder.manualTransfer(0);

    // ---- Intake: Y toggles IN, hold X runs it OUT ----
    if (gamepad2.y && !yWas) intakeOn = !intakeOn;
    yWas = gamepad2.y;
    if (gamepad2.x)     feeder.manualIntake(-Intake.MAIN_POWER);
    else if (intakeOn)  feeder.manualIntake(Intake.MAIN_POWER);
    else                feeder.manualIntake(0);

    feeder.update();

    // ---- Telemetry ----
    double rpm = shooter.getCurrentRpm();
    if (feeder.isRapidFiring()) {
      telemetry.addLine(">>>>>>>>>>  SHOOTING  <<<<<<<<<<");
    } else if (feeder.isVolleyActive()) {
      telemetry.addLine("RT pressed: waiting for READY, then fires...");
    } else if (!flywheelOn) {
      telemetry.addLine("FLYWHEEL: OFF   -> GP2 A to start");
    } else if (ready) {
      telemetry.addLine("#####  FLYWHEEL: READY  -> GP2 RT to shoot  #####");
    } else {
      telemetry.addLine(String.format("FLYWHEEL: spinning up ... %.0f of %.0f rpm", rpm, targetRpm));
    }
    telemetry.addData("Speed", "%.0f / %.0f rpm  (GP2 d-pad up/down)", rpm, targetRpm);
    String fault = shooter.getFaultText();
    if (fault != null) telemetry.addLine("!! " + fault);
    telemetry.addData("Last shooting", feeder.getLastBurstEnd());
    telemetry.addData("Intake", gamepad2.x ? "OUT (X)" : feeder.isRapidFiring() ? "IN (shooting)"
        : intakeOn ? "IN (Y toggles)" : "off   (Y toggles)");
    telemetry.addData("Drive", scale < 1.0 ? "SLOW" : "normal");
    if (!note.isEmpty()) telemetry.addLine(">> " + note);
    telemetry.update();
  }

  @Override
  public void stop() {
    frontLeft.setPower(0);
    frontRight.setPower(0);
    backLeft.setPower(0);
    backRight.setPower(0);
    feeder.cancelQueued();
    feeder.manualTransfer(0);
    feeder.manualIntake(0);
    shooter.stop();
  }
}
