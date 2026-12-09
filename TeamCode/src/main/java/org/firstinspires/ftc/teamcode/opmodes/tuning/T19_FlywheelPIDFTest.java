package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.Feeder;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

import java.util.List;

/**
 * T19 -- FLYWHEEL PIDF TEST. Tunes the real Shooter class (the one every match OpMode uses) and
 * MEASURES what matters, so tuning is numbers, not guessing:
 * <ul>
 *   <li><b>Overshoot</b>: how far past the target the wheel goes after a speed change.</li>
 *   <li><b>Rise / settle time</b>: how long until it is close / until it stays close.</li>
 *   <li><b>Recovery</b>: after each ball, how far the wheel drops and how long to get back.</li>
 *   <li><b>Battery</b>: the volts, and the feedforward power that compensates for them.</li>
 * </ul>
 *
 * <h2>Gamepad 1</h2>
 * <pre>
 *   A              flywheel on/off              D-pad up/down   target RPM +/- 50
 *   D-pad L/R      pick a setting               Y / X           setting up / down
 *   RT (hold)      feed balls non-stop           RB              shoot all (one click volley)
 *   B              clear the I term              Back            reset settings to the team's
 * </pre>
 * Nothing is saved: write the numbers shown at the bottom into RobotConstants.Shoot.
 */
@TeleOp(name = "T19 Flywheel PIDF Test", group = "Test")
public class T19_FlywheelPIDFTest extends OpMode {

    private static final String[] NAMES = {"KV", "KP", "KI", "KS", "FILTER s", "BOOST"};
    private static final double[] STEPS = {0.000005, 0.00005, 0.00005, 0.01, 0.01, 0};

    private List<LynxModule> hubs;
    private Shooter shooter;
    private Feeder feeder;
    private final Gamepad prev = new Gamepad();

    private boolean on = false;
    private double target = RobotConstants.Shoot.DEFAULT_RPM;
    private int sel = 0;

    // ---- Step measurement ----
    private long stepStartNano = -1;
    private double riseMs = -1, settleMs = -1, overshoot = 0, undershoot = 0;
    private long withinSinceNano = -1;
    private boolean reached = false;

    // ---- Shot recovery measurement ----
    private boolean inDip = false;
    private long dipStartNano;
    private double dipMin;
    private final double[] recMs = new double[4];
    private final double[] recDrop = new double[4];
    private int recCount = 0;

    private long lastLoopNano;
    private double loopMs;

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        shooter = new Shooter(hardwareMap);
        feeder = new Feeder(hardwareMap, shooter);
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
        telemetry.setMsTransmissionInterval(100);
        telemetry.addLine("T19 FLYWHEEL PIDF TEST. Balls WILL fly if you feed. Press START.");
        telemetry.update();
    }

    @Override
    public void start() { lastLoopNano = System.nanoTime(); }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        long now = System.nanoTime();
        loopMs = 0.9 * loopMs + 0.1 * (now - lastLoopNano) / 1e6;
        lastLoopNano = now;

        buttons();

        if (on) shooter.setTargetRpm(target); else shooter.idle();
        shooter.update();

        feeder.setRapidFire(on && gamepad1.right_trigger > 0.5);
        feeder.update();

        measure(now);
        screen();
        prev.copy(gamepad1);
    }

    private void buttons() {
        if (gamepad1.a && !prev.a) { on = !on; newStep(); }
        if (gamepad1.dpad_up && !prev.dpad_up) {
            target = Math.min(RobotConstants.Shoot.MAX_FLYWHEEL_RPM, target + 50);
            newStep();
        }
        if (gamepad1.dpad_down && !prev.dpad_down) { target = Math.max(500, target - 50); newStep(); }
        if (gamepad1.dpad_right && !prev.dpad_right) sel = (sel + 1) % NAMES.length;
        if (gamepad1.dpad_left && !prev.dpad_left) sel = (sel + NAMES.length - 1) % NAMES.length;
        if (gamepad1.y && !prev.y) change(+1);
        if (gamepad1.x && !prev.x) change(-1);
        if (gamepad1.b && !prev.b) shooter.resetIntegral();
        if (gamepad1.right_bumper && !prev.right_bumper && on) {
            feeder.startVolley(RobotConstants.Feed.VOLLEY_BALLS, false);
        }
        if (gamepad1.back && !prev.back) {
            RobotConstants.Shoot.KV = 0.000373;
            RobotConstants.Shoot.KP = 0.00030;
            RobotConstants.Shoot.KI = 0.00030;
            RobotConstants.Shoot.KS = 0.0;
            RobotConstants.Shoot.RPM_FILTER_TAU_SEC = 0.04;
            RobotConstants.Shoot.RECOVERY_BOOST = false;
            shooter.resetIntegral();
        }
    }

    private void change(int dir) {
        switch (sel) {
            case 0: RobotConstants.Shoot.KV = Math.max(0, RobotConstants.Shoot.KV + dir * STEPS[0]); break;
            case 1: RobotConstants.Shoot.KP = Math.max(0, RobotConstants.Shoot.KP + dir * STEPS[1]); break;
            case 2: RobotConstants.Shoot.KI = Math.max(0, RobotConstants.Shoot.KI + dir * STEPS[2]);
                    shooter.resetIntegral(); break;
            case 3: RobotConstants.Shoot.KS = Math.max(0, RobotConstants.Shoot.KS + dir * STEPS[3]); break;
            case 4: RobotConstants.Shoot.RPM_FILTER_TAU_SEC =
                    Math.max(0, RobotConstants.Shoot.RPM_FILTER_TAU_SEC + dir * STEPS[4]); break;
            default: RobotConstants.Shoot.RECOVERY_BOOST = !RobotConstants.Shoot.RECOVERY_BOOST; break;
        }
    }

    private void newStep() {
        stepStartNano = System.nanoTime();
        riseMs = settleMs = -1;
        overshoot = undershoot = 0;
        withinSinceNano = -1;
        reached = false;
    }

    /** Overshoot / rise / settle after a speed change, and drop / recovery after each ball. */
    private void measure(long now) {
        if (!on) return;
        double rpm = shooter.getCurrentRpm();
        double err = rpm - target;                  // + = too fast
        double sinceStep = (now - stepStartNano) / 1e6;

        if (!reached && Math.abs(err) < RobotConstants.Shoot.RPM_TOLERANCE) {
            reached = true;
            riseMs = sinceStep;
        }
        if (reached && settleMs < 0) {
            overshoot = Math.max(overshoot, err);
            undershoot = Math.min(undershoot, err);
            if (Math.abs(err) < 30) {
                if (withinSinceNano < 0) withinSinceNano = now;
                if ((now - withinSinceNano) / 1e6 >= 300) settleMs = (withinSinceNano - stepStartNano) / 1e6;
            } else {
                withinSinceNano = -1;
            }
        }

        // A ball: the wheel was settled and suddenly fell 100+ below target.
        if (!inDip && settleMs >= 0 && -err > 100) {
            inDip = true;
            dipStartNano = now;
            dipMin = rpm;
        } else if (inDip) {
            dipMin = Math.min(dipMin, rpm);
            if (Math.abs(err) < 40) {
                inDip = false;
                int i = recCount % recMs.length;
                recMs[i] = (now - dipStartNano) / 1e6;
                recDrop[i] = target - dipMin;
                recCount++;
            }
        }
    }

    private void screen() {
        double rpm = shooter.getCurrentRpm();
        telemetry.addLine(on ? String.format("FLYWHEEL ON  %s", shooter.isAtSpeed() ? "READY" : "...")
                             : "FLYWHEEL OFF  (CROSS = on)");
        telemetry.addData("Target / now", "%4.0f / %4.0f rpm  (err %+4.0f)", target, rpm, rpm - target);
        telemetry.addData("Power", "%.3f = F %.3f + P %+.3f + I %+.3f",
                shooter.getPower(), shooter.getFfPower(), shooter.getPPower(), shooter.getIPower());
        telemetry.addData("Battery", "%.2f V  (feedforward x %.3f for it)",
                shooter.getBatteryVolts(), 12.0 / shooter.getBatteryVolts());
        telemetry.addLine();
        telemetry.addLine("--- AFTER LAST SPEED CHANGE ---");
        telemetry.addData("Rise to +/-60", riseMs < 0 ? "-" : String.format("%.0f ms", riseMs));
        telemetry.addData("OVERSHOOT", reached ? String.format("%+.0f rpm %s", overshoot,
                overshoot > 60 ? "<< TOO MUCH" : "ok") : "-");
        telemetry.addData("Settled +/-30", settleMs < 0 ? (reached ? "not yet" : "-")
                : String.format("%.0f ms", settleMs));
        telemetry.addLine("--- AFTER EACH BALL (newest first) ---");
        if (recCount == 0) telemetry.addLine("  shoot some balls (hold R2, or tap R1)");
        for (int k = 0; k < Math.min(recCount, recMs.length); k++) {
            int i = (recCount - 1 - k) % recMs.length;
            telemetry.addLine(String.format("  dropped %4.0f rpm, back in %4.0f ms", recDrop[i], recMs[i]));
        }
        telemetry.addData("Last volley", feeder.getLastBurstEnd());
        telemetry.addLine();
        telemetry.addLine("--- SETTINGS (D-pad L/R pick, TRIANGLE up, SQUARE down) ---");
        String[] vals = {
                String.format("%.6f", RobotConstants.Shoot.KV),
                String.format("%.5f", RobotConstants.Shoot.KP),
                String.format("%.5f", RobotConstants.Shoot.KI),
                String.format("%.3f", RobotConstants.Shoot.KS),
                String.format("%.3f", RobotConstants.Shoot.RPM_FILTER_TAU_SEC),
                RobotConstants.Shoot.RECOVERY_BOOST ? "ON" : "off"};
        for (int i = 0; i < NAMES.length; i++) {
            telemetry.addLine(String.format("%s %-9s %s", i == sel ? ">>" : "  ", NAMES[i], vals[i]));
        }
        telemetry.addLine();
        telemetry.addLine("HOW: 1) KI=0, KP=0: KV until 'now' sits near target.");
        telemetry.addLine("2) KP up until it recovers fast WITHOUT overshoot > 60.");
        telemetry.addLine("3) KI up a little if it sits a bit off. Overshoot? less KP/KI.");
        telemetry.addData("loop", "%.0f ms", loopMs);
        telemetry.update();
    }

    @Override
    public void stop() {
        feeder.cancelQueued();
        shooter.stop();
    }
}
