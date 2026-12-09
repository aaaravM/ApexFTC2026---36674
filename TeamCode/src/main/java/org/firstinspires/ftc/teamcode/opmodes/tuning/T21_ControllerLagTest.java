package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.Odometry;
import org.firstinspires.ftc.teamcode.vision.HiveTracker;

import java.util.List;

/**
 * T21 -- WHERE DOES THE INPUT DELAY COME FROM? Answers it with numbers, three suspects at once:
 *
 * <ol>
 *   <li><b>Stick drift.</b> Let go of the sticks: any axis that does not read ~0 is drifting.
 *       Drift makes the robot creep, it does not make it late. Fix: STICK_DEADBAND.</li>
 *   <li><b>The WiFi / Driver Station.</b> How many controller updates reach the robot per second,
 *       and the longest gap between two. Wiggle a stick: healthy is 20+ per second and gaps under
 *       ~100 ms. Big gaps = the delay is in the air, not the code (change WiFi channel, move the
 *       Driver Hub closer, controller in X mode / USB, etc.). Also: A = "echo" -- the controller
 *       buzzes the moment the robot sees the press. If even that feels late, it is the link.</li>
 *   <li><b>The code loop.</b> How long one loop takes, and which part costs what, with the
 *       camera running like in a match. B turns the camera off, X the camera preview, so you
 *       can SEE what the camera costs.</li>
 * </ol>
 * GP1 drives the robot (to feel it). Y changes the stick feel (1.0 linear / 1.5 / 2.0 squared).
 */
@TeleOp(name = "T21 Controller + Lag Test", group = "Test")
public class T21_ControllerLagTest extends OpMode {

    private List<LynxModule> hubs;
    private MecanumDrive drive;
    private Odometry odometry;
    private HiveTracker hive;
    private final Gamepad prev = new Gamepad();

    private boolean cameraOn = true, previewOn = true;

    // ---- Loop timing ----
    private long lastLoopNano;
    private double loopAvg, loopWorst, worstWindow, odoMs, hiveMs, driveMs, teleMs;
    private long windowStart;

    // ---- Gamepad link ----
    private long lastStamp = -1, lastStampNano = -1;
    private int updatesThisSec;
    private double updatesPerSec, longestGapMs, gapWindow;
    private long secStart;

    // ---- Drift: biggest reading per axis over the last 3 s ----
    private final double[] driftNow = new double[8], drift = new double[8];
    private long driftStart;

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        drive = new MecanumDrive(hardwareMap);
        odometry = new Odometry(hardwareMap);
        hive = new HiveTracker(hardwareMap);   // camera running, as in a match
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
        telemetry.setMsTransmissionInterval(100);
        telemetry.addLine("T21 CONTROLLER + LAG TEST. Press START.");
        telemetry.update();
    }

    @Override
    public void start() {
        lastLoopNano = windowStart = secStart = driftStart = System.nanoTime();
    }

    @Override
    public void loop() {
        long t0 = System.nanoTime();
        for (LynxModule hub : hubs) hub.clearBulkCache();
        double ms = (t0 - lastLoopNano) / 1e6;
        lastLoopNano = t0;
        loopAvg = 0.9 * loopAvg + 0.1 * ms;
        worstWindow = Math.max(worstWindow, ms);
        if (t0 - windowStart > 3_000_000_000L) { loopWorst = worstWindow; worstWindow = 0; windowStart = t0; }

        // ---- What each part costs ----
        long a = System.nanoTime();
        odometry.update();
        long b = System.nanoTime();
        hive.update(odometry, 0);
        long c = System.nanoTime();
        double scale = 1.0;
        drive.driveRobotCentric(MecanumDrive.shapeStick(-gamepad1.left_stick_y) * scale,
                MecanumDrive.shapeStick(-gamepad1.left_stick_x) * scale,
                MecanumDrive.shapeStick(-gamepad1.right_stick_x) * scale);
        long d = System.nanoTime();
        odoMs = 0.9 * odoMs + 0.1 * (b - a) / 1e6;
        hiveMs = 0.9 * hiveMs + 0.1 * (c - b) / 1e6;
        driveMs = 0.9 * driveMs + 0.1 * (d - c) / 1e6;

        buttons();
        link(t0);
        drift(t0);

        long e = System.nanoTime();
        screen();
        teleMs = 0.9 * teleMs + 0.1 * (System.nanoTime() - e) / 1e6;
        prev.copy(gamepad1);
    }

    private void buttons() {
        // ECHO: buzz + light the instant the robot sees A. Feels late? The link is slow.
        if (gamepad1.a && !prev.a) {
            gamepad1.rumble(120);
            gamepad1.setLedColor(0, 1, 0, 300);
        }
        if (gamepad1.b && !prev.b) {
            cameraOn = !cameraOn;
            try {
                if (cameraOn) hive.getVisionPortal().resumeStreaming();
                else hive.getVisionPortal().stopStreaming();
            } catch (RuntimeException ignored) { }
        }
        if (gamepad1.x && !prev.x) {
            previewOn = !previewOn;
            try {
                if (previewOn) hive.getVisionPortal().resumeLiveView();
                else hive.getVisionPortal().stopLiveView();
            } catch (RuntimeException ignored) { }
        }
        if (gamepad1.y && !prev.y) {
            double cv = RobotConstants.Drive.STICK_CURVE;
            RobotConstants.Drive.STICK_CURVE = cv < 1.25 ? 1.5 : cv < 1.75 ? 2.0 : 1.0;
        }
    }

    /** How often new controller data arrives from the Driver Station. */
    private void link(long now) {
        long stamp = gamepad1.timestamp;
        if (stamp != lastStamp) {
            if (lastStampNano > 0) gapWindow = Math.max(gapWindow, (now - lastStampNano) / 1e6);
            lastStamp = stamp;
            lastStampNano = now;
            updatesThisSec++;
        }
        if (now - secStart >= 1_000_000_000L) {
            updatesPerSec = updatesThisSec;
            longestGapMs = gapWindow;
            updatesThisSec = 0;
            gapWindow = 0;
            secStart = now;
        }
    }

    private void drift(long now) {
        double[] v = {gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x,
                gamepad1.right_stick_y, gamepad2.left_stick_x, gamepad2.left_stick_y,
                gamepad2.right_stick_x, gamepad2.right_stick_y};
        for (int i = 0; i < 8; i++) driftNow[i] = Math.max(driftNow[i], Math.abs(v[i]));
        if (now - driftStart > 3_000_000_000L) {
            System.arraycopy(driftNow, 0, drift, 0, 8);
            java.util.Arrays.fill(driftNow, 0);
            driftStart = now;
        }
    }

    private void screen() {
        double db = RobotConstants.Drive.STICK_DEADBAND;
        telemetry.addLine("=== 1. STICK DRIFT (let go of ALL sticks for 3 s) ===");
        String[] n = {"GP1 L-x", "GP1 L-y", "GP1 R-x", "GP1 R-y", "GP2 L-x", "GP2 L-y", "GP2 R-x", "GP2 R-y"};
        double worst = 0;
        for (int i = 0; i < 8; i += 2) {
            telemetry.addLine(String.format("  %s %.3f %s   %s %.3f %s", n[i], drift[i], drift[i] > db ? "DRIFT" : "ok   ",
                    n[i + 1], drift[i + 1], drift[i + 1] > db ? "DRIFT" : "ok"));
            worst = Math.max(worst, Math.max(drift[i], drift[i + 1]));
        }
        telemetry.addLine(worst > db
                ? String.format("  -> drift %.2f > deadband %.2f: robot will CREEP. Tell coach.", worst, db)
                : String.format("  -> no drift past the deadband (%.2f). Sticks are fine.", db));

        telemetry.addLine("=== 2. WIFI LINK (wiggle a GP1 stick) ===");
        telemetry.addData("  updates/s", "%.0f %s", updatesPerSec, updatesPerSec < 15 ? "LOW" : "ok");
        telemetry.addData("  longest gap", "%.0f ms %s", longestGapMs,
                longestGapMs > 150 ? "<< WIFI DELAY" : "ok");
        telemetry.addLine("  CROSS = echo buzz. Late buzz = Driver Station/WiFi, not code.");

        telemetry.addLine("=== 3. CODE LOOP ===");
        telemetry.addData("  loop", "%.0f ms avg, %.0f ms worst %s", loopAvg, loopWorst,
                loopWorst > 60 ? "<< SLOW" : "ok");
        telemetry.addData("  odometry", "%.1f ms", odoMs);
        telemetry.addData("  camera read", "%.1f ms", hiveMs);
        telemetry.addData("  drive motors", "%.1f ms", driveMs);
        telemetry.addData("  screen", "%.1f ms", teleMs);
        telemetry.addData("  camera", "%s %.0f fps (CIRCLE) | preview %s (SQUARE)", cameraOn ? "ON" : "OFF",
                hive.getVisionPortal().getFps(), previewOn ? "ON" : "OFF");
        telemetry.addData("  stick feel", "%.1f (TRIANGLE: 1.0 linear / 1.5 / 2.0 squared)",
                RobotConstants.Drive.STICK_CURVE);
        telemetry.update();
    }

    @Override
    public void stop() {
        drive.stop();
        hive.close();
    }
}
