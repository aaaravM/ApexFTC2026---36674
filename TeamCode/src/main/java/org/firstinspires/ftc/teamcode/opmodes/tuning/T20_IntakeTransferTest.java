package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.Feeder;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

import java.util.List;

/**
 * T20 -- INTAKE + TRANSFER ONLY, with the percentages changeable live. Same buttons and the same
 * "intake on -> transfer at a slower %" rule as the APEX TeleOp, so what works here works there.
 *
 * <h2>Gamepad 1</h2>
 * <pre>
 *   RT (click)     intake IN  on/off            LT (click)   intake OUT on/off
 *   RB (click)     transfer   on/off            LB (hold)    transfer backward
 *   D-pad L/R      pick which % to change       D-pad up/dn  that % +/- 5
 *   A              flywheel on/off (Shoot.DEFAULT_RPM), to see balls actually leave
 *   B              everything off
 * </pre>
 * Nothing is saved: write the % you like into RobotConstants (shown at the bottom).
 */
@TeleOp(name = "T20 Intake + Transfer Test", group = "Test")
public class T20_IntakeTransferTest extends OpMode {

    private static final String[] NAMES = {
            "Intake power", "Transfer WITH intake on", "Transfer with intake OFF"};

    private List<LynxModule> hubs;
    private Feeder feeder;
    private Shooter shooter;
    private DcMotorEx intakeMotor, transferMotor;   // for the speed / current readouts only
    private final Gamepad prev = new Gamepad();

    private int intakeMode = 0;
    private boolean transferOn = false;
    private boolean flywheelOn = false;
    private int sel = 1;
    private final boolean[] rt = new boolean[1], lt = new boolean[1];

    private double transferApplied, intakeApplied;
    private long lastAmpsNano = -1;
    private double intakeAmps, transferAmps;

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        shooter = new Shooter(hardwareMap);
        feeder = new Feeder(hardwareMap, shooter);
        intakeMotor = hardwareMap.tryGet(DcMotorEx.class, RobotConstants.Names.INTAKE);
        transferMotor = hardwareMap.tryGet(DcMotorEx.class, RobotConstants.Names.FEEDER);
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
        telemetry.setMsTransmissionInterval(100);
        telemetry.addLine("T20 INTAKE + TRANSFER TEST. Press START.");
        if (!feeder.hasIntake()) telemetry.addLine("!! No 'intakemain' in the robot config");
        telemetry.update();
    }

    private static boolean click(float trigger, boolean[] held) {
        if (!held[0] && trigger > 0.5) { held[0] = true; return true; }
        if (held[0] && trigger < 0.2) held[0] = false;
        return false;
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();

        // ---- Toggles ----
        if (click(gamepad1.right_trigger, rt)) intakeMode = intakeMode == 1 ? 0 : 1;
        if (click(gamepad1.left_trigger, lt))  intakeMode = intakeMode == -1 ? 0 : -1;
        if (gamepad1.right_bumper && !prev.right_bumper) transferOn = !transferOn;
        if (gamepad1.a && !prev.a) flywheelOn = !flywheelOn;
        if (gamepad1.b && !prev.b) { intakeMode = 0; transferOn = false; flywheelOn = false; }

        // ---- Percentages ----
        if (gamepad1.dpad_right && !prev.dpad_right) sel = (sel + 1) % NAMES.length;
        if (gamepad1.dpad_left && !prev.dpad_left) sel = (sel + NAMES.length - 1) % NAMES.length;
        int step = (gamepad1.dpad_up && !prev.dpad_up) ? 1 : (gamepad1.dpad_down && !prev.dpad_down) ? -1 : 0;
        if (step != 0) {
            switch (sel) {
                case 0: Intake.MAIN_POWER = clip(Intake.MAIN_POWER + step * 0.05); break;
                case 1: RobotConstants.Feed.TRANSFER_WITH_INTAKE_POWER =
                        clip(RobotConstants.Feed.TRANSFER_WITH_INTAKE_POWER + step * 0.05); break;
                default: RobotConstants.Feed.TRANSFER_CLICK_POWER =
                        clip(RobotConstants.Feed.TRANSFER_CLICK_POWER + step * 0.05); break;
            }
        }

        // ---- Apply: the same rule as the APEX TeleOp ----
        intakeApplied = intakeMode * Intake.MAIN_POWER;
        double mag = intakeMode != 0 ? RobotConstants.Feed.TRANSFER_WITH_INTAKE_POWER
                                     : RobotConstants.Feed.TRANSFER_CLICK_POWER;
        transferApplied = gamepad1.left_bumper ? -mag : transferOn ? mag : 0;
        feeder.manualIntake(intakeApplied);
        feeder.manualTransfer(transferApplied);
        feeder.update();

        if (flywheelOn) shooter.setTargetRpm(RobotConstants.Shoot.DEFAULT_RPM); else shooter.idle();
        shooter.update();

        screen();
        prev.copy(gamepad1);
    }

    private static double clip(double v) { return Math.round(Math.max(0.05, Math.min(1.0, v)) * 100) / 100.0; }

    private void screen() {
        telemetry.addData("INTAKE  ", "%s  power %+.2f", intakeMode > 0 ? "IN " : intakeMode < 0 ? "OUT" : "off",
                intakeApplied);
        telemetry.addData("TRANSFER", "%s  power %+.2f  %s",
                transferApplied > 0 ? "ON  " : transferApplied < 0 ? "BACK" : "off ", transferApplied,
                transferApplied == 0 ? "" : intakeMode != 0 ? "(slow: intake is on)" : "(full rule)");
        telemetry.addData("FLYWHEEL", flywheelOn
                ? String.format("ON %.0f / %.0f rpm", shooter.getCurrentRpm(), RobotConstants.Shoot.DEFAULT_RPM)
                : "off (CROSS)");

        // Motor speed and current: a jam shows as high current with low speed.
        long now = System.nanoTime();
        if (lastAmpsNano < 0 || now - lastAmpsNano > 250_000_000L) {
            intakeAmps = intakeMotor != null ? intakeMotor.getCurrent(CurrentUnit.AMPS) : 0;
            transferAmps = transferMotor != null ? transferMotor.getCurrent(CurrentUnit.AMPS) : 0;
            lastAmpsNano = now;
        }
        if (intakeMotor != null) telemetry.addData("Intake motor  ", "%6.0f ticks/s  %.1f A",
                intakeMotor.getVelocity(), intakeAmps);
        if (transferMotor != null) telemetry.addData("Transfer motor", "%6.0f ticks/s  %.1f A",
                transferMotor.getVelocity(), transferAmps);
        telemetry.addLine();
        telemetry.addLine("--- PERCENTAGES (D-pad L/R pick, up/down change) ---");
        double[] v = {Intake.MAIN_POWER, RobotConstants.Feed.TRANSFER_WITH_INTAKE_POWER,
                RobotConstants.Feed.TRANSFER_CLICK_POWER};
        for (int i = 0; i < NAMES.length; i++) {
            telemetry.addLine(String.format("%s %-26s %3.0f%%", i == sel ? ">>" : "  ", NAMES[i], v[i] * 100));
        }
        telemetry.addLine();
        telemetry.addLine("R2 intake IN | L2 intake OUT | R1 transfer | L1 back");
        telemetry.addLine("CROSS flywheel | CIRCLE all off");
        telemetry.addLine("Like it? Photo this screen -> numbers go into the code.");
        telemetry.update();
    }

    @Override
    public void stop() {
        feeder.manualIntake(0);
        feeder.manualTransfer(0);
        shooter.stop();
    }
}
