package org.firstinspires.ftc.teamcode.opmodes.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.pedro.PedroConstants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;

import static com.pedropathing.api.Paths.*;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

/**
 * Shoot 4 Auto
 *   1. Flywheel spins up to 2350 RPM right at START (so it's ready when we arrive).
 *   2. Drive path1 (curve from start to the shooting spot).
 *   3. PAUSE at the shooting spot: wait until flywheel is at speed, then turn on the
 *      INTAKE + TRANSFER and keep them running continuously.
 *      Each shot makes the flywheel RPM dip - we count the dips. After 4 shots
 *      (or SHOOT_MAX_MS as a backup) everything stops.
 *   4. Stop flywheel, transfer and intake.
 *
 * Flywheel control = same FF + P as "Dual Flywheel FF+P Tuner":
 *   power = kV * RPM * (12 / battery) + kP * error   -> SAME power to Flywheel and flywheel_2
 */
@Autonomous(name = "Shoot 4 Auto", group = "Comp")
public class Shoot4Auto extends OpMode {

  // ---------------- SHOOTER SETTINGS (your tuned values) ----------------
  static final double TARGET_RPM = 2350;
  static final double KV = 0.000373;
  static final double KP = 0.00030;
  static final double FILTER = 0.6;               // RPM smoothing, same as tuner

  // ---------------- SHOOTING SEQUENCE SETTINGS (TUNE these) ----------------
  static final int    BALLS_TO_SHOOT   = 4;
  static final double TRANSFER_POWER   = 1.0;     // + = toward flywheel ("UP" in T12)
  static final double RPM_TOLERANCE    = 60;      // "at speed" = within this many RPM of target
  static final double AT_SPEED_HOLD_MS = 150;     // must stay at speed this long before feeding starts
  static final double MAX_WAIT_MS      = 2000;    // if it never gets to speed, start feeding anyway

  // Shot counting: a ball hitting the flywheel makes RPM dip.
  static final double DIP_RPM          = 150;     // RPM drop below target that counts as a shot
  static final double REARM_RPM        = 60;      // must recover to within this before the next dip counts
  static final double SHOOT_MAX_MS     = 4000;    // backup: stop feeding after this long no matter what
  static final double AFTER_LAST_MS    = 250;     // keep feeding a bit after shot 4 so it fully clears

  // ---------------- PATH (from your Paths code) ----------------
  private final PoseFactory p = PoseFactory.degrees();
  private final Pose start         = p.of(12.1684, 74.8629, 0);
  private final Pose path1End      = p.of(57.5019, 14.5265, 90);
  private final Pose path1Control1 = p.of(21.9311, 23.1144, 0);

  private Path path1() {
    return curve(start, path1Control1, path1End).linear(start, path1End);
  }

  // ---------------- HARDWARE ----------------
  private Follower follower;
  private DcMotorEx flywheel, flywheel2;
  private DcMotor transfer;
  private Intake intake;
  private VoltageSensor battery;

  // ---------------- STATE ----------------
  private enum ShotState { DRIVING, WAIT_FOR_SPEED, FEEDING, FINISHING, DONE }
  private ShotState shotState = ShotState.DRIVING;
  private int ballsShot = 0;
  private boolean flywheelOn = true;
  private double filteredRPM = 0;
  private final ElapsedTime stateTimer = new ElapsedTime();
  private final ElapsedTime atSpeedTimer = new ElapsedTime();
  private boolean wasAtSpeed = false;
  private boolean dipArmed = true;

  private Command autoRoutine() {
    return sequential(
        follow(follower, path1()),          // drive to shooting spot
        instant(this::beginShooting)        // then start the 4-ball sequence (runs in loop())
    );
  }

  @Override
  public void init() {
    Scheduler.reset();
    follower = PedroConstants.createFollower(hardwareMap);
    follower.setPose(start);
    follower.update();

    boolean rev = RobotConstants.Shoot.REVERSE_FLYWHEEL;
    flywheel = hardwareMap.get(DcMotorEx.class, RobotConstants.Names.FLYWHEEL);
    flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
    flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);     // encoder still reads
    flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    flywheel.setDirection(rev ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

    flywheel2 = hardwareMap.get(DcMotorEx.class, RobotConstants.Names.FLYWHEEL_2);
    flywheel2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    flywheel2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    flywheel2.setDirection(rev ? DcMotorSimple.Direction.FORWARD : DcMotorSimple.Direction.REVERSE);

    transfer = hardwareMap.get(DcMotor.class, RobotConstants.Names.FEEDER);
    transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    transfer.setPower(0);

    intake = new Intake(hardwareMap);   // intakemain + leftintake + rightintake

    battery = hardwareMap.voltageSensor.iterator().next();

    telemetry.addLine("Shoot 4 Auto ready. Flywheel spins up at START.");
    telemetry.update();
  }

  @Override
  public void start() {
    schedule(autoRoutine());
  }

  @Override
  public void loop() {
    follower.update();
    Scheduler.execute();

    updateFlywheel();
    updateShooting();

    telemetry.addData("Shot state", shotState);
    telemetry.addData("Balls shot", "%d / %d", ballsShot, BALLS_TO_SHOOT);
    telemetry.addData("Target RPM", flywheelOn ? TARGET_RPM : 0);
    telemetry.addData("Actual RPM", "%.0f", filteredRPM);
    telemetry.addData("X", "%.1f", follower.pose().x());
    telemetry.addData("Y", "%.1f", follower.pose().y());
    telemetry.addData("Heading", "%.1f", Math.toDegrees(follower.pose().heading()));
    telemetry.update();
  }

  @Override
  public void stop() {
    flywheel.setPower(0);
    flywheel2.setPower(0);
    transfer.setPower(0);
    intake.stop();
  }

  // ---------------- FLYWHEEL: FF + P, one loop, same power to both motors ----------------
  private void updateFlywheel() {
    double rawRPM = flywheel.getVelocity() / RobotConstants.Shoot.FLYWHEEL_TICKS_PER_REV * 60.0;
    filteredRPM = FILTER * filteredRPM + (1 - FILTER) * rawRPM;

    double power = 0;
    if (flywheelOn) {
      double ff = KV * TARGET_RPM * (12.0 / battery.getVoltage());
      power = ff + KP * (TARGET_RPM - filteredRPM);
      power = Math.max(0, Math.min(1, power));
    }
    flywheel.setPower(power);
    flywheel2.setPower(power);
  }

  // ---------------- SHOOTING: wait for speed -> intake + transfer ON continuously ----------------
  private void beginShooting() {
    ballsShot = 0;
    enter(ShotState.WAIT_FOR_SPEED);
  }

  private void feedOn()  { transfer.setPower(TRANSFER_POWER); intake.in(); }
  private void feedOff() { transfer.setPower(0);              intake.stop(); }

  private void updateShooting() {
    switch (shotState) {
      case DRIVING:
      case DONE:
        feedOff();
        break;

      case WAIT_FOR_SPEED: {
        feedOff();
        boolean atSpeed = Math.abs(TARGET_RPM - filteredRPM) < RPM_TOLERANCE;
        if (atSpeed && !wasAtSpeed) atSpeedTimer.reset();
        wasAtSpeed = atSpeed;

        boolean steady = atSpeed && atSpeedTimer.milliseconds() >= AT_SPEED_HOLD_MS;
        if (steady || stateTimer.milliseconds() >= MAX_WAIT_MS) {
          dipArmed = true;
          enter(ShotState.FEEDING);
        }
        break;
      }

      case FEEDING: {
        feedOn();   // runs continuously - no pauses between balls

        // count each RPM dip as one shot
        double drop = TARGET_RPM - filteredRPM;
        if (dipArmed && drop > DIP_RPM) {
          ballsShot++;
          dipArmed = false;
        } else if (!dipArmed && drop < REARM_RPM) {
          dipArmed = true;
        }

        if (ballsShot >= BALLS_TO_SHOOT || stateTimer.milliseconds() >= SHOOT_MAX_MS) {
          enter(ShotState.FINISHING);
        }
        break;
      }

      case FINISHING:
        feedOn();
        if (stateTimer.milliseconds() >= AFTER_LAST_MS) {
          feedOff();
          flywheelOn = false;   // all done - spin down
          enter(ShotState.DONE);
        }
        break;
    }
  }

  private void enter(ShotState next) {
    shotState = next;
    stateTimer.reset();
    wasAtSpeed = false;
  }
}
