package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.RobotConstants;

import java.util.Iterator;

/**
 * Flywheel shooter, controlled by RPM.
 *
 * <h2>The control is the team's own, copied from the code that already works</h2>
 * This is the same controller as the team's "Dual Flywheel FF+P Tuner", ApexTeleOp and
 * Shoot4Auto (branch code-v1), which is proven on this robot:
 * <pre>
 *   rpm   = Flywheel encoder only, smoothed:  rpm = FILTER*rpm + (1-FILTER)*raw
 *   power = KV * target * (12 / battery volts)  +  KP * (target - rpm)      clamped 0..1
 *   the SAME power goes to Flywheel and flywheel_2
 * </pre>
 * Plus one addition (2026-12-08): when a ball knocks the wheel more than RECOVER_BAND_RPM below
 * target, the extra error uses KP_RECOVER, so the wheel is back to speed before the next ball.
 *
 * <p>Two motors on one shaft get one power from one loop. The earlier version ran the Hub's
 * velocity PID on each motor separately and averaged both encoders; on this robot only the
 * "Flywheel" motor's encoder is read, so the average came out at half speed, READY never
 * appeared, and flywheel_2 was left uncontrolled.
 *
 * <p>Both motors run in RUN_WITHOUT_ENCODER (the encoder still reads) and coast when off.
 * Gearing: two 6000 RPM motors geared 2:1 down, so every RPM here is FLYWHEEL RPM
 * ({@link RobotConstants.Shoot#FLYWHEEL_TICKS_PER_REV} = 56).
 *
 * <h2>Call {@link #update()} once per loop</h2>
 * It reads the speed and re-applies the power. {@link #setTargetRpm(double)} sets the goal and
 * also applies the power, so callers that only call that every loop still work.
 */
public class Shooter {

    private final DcMotorEx primary;     // "Flywheel": has the encoder this class reads
    private final DcMotorEx secondary;   // "flywheel_2": same power, encoder not used. Null if absent.
    private final VoltageSensor battery; // null if the SDK reports none; 12 V is then assumed

    /** What was asked for. */
    private double goalRpm;
    /** What the controller is aiming at right now; trails the goal only if ramping is on. */
    private double commandedRpm;
    /** Raw power last sent to both motors, 0..1. */
    private double power;
    /** True while a tuning OpMode drives raw power; the controller then leaves the motors alone. */
    private boolean rawMode;

    private double rawRpm;
    private double filteredRpm;
    private long lastSampleNano = -1;

    private double volts = 12.0;
    private long lastVoltNano = -1;

    private double atSpeedSinceSec = -1;
    private double jammedSinceSec = -1;
    private double noEncoderSinceSec = -1;
    private long lastCommandNano;

    public Shooter(HardwareMap hardwareMap) {
        primary = hardwareMap.get(DcMotorEx.class, RobotConstants.Names.FLYWHEEL);
        primary.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        primary.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // encoder still reads
        primary.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        primary.setDirection(RobotConstants.Shoot.REVERSE_FLYWHEEL
                ? DcMotorSimple.Direction.REVERSE
                : DcMotorSimple.Direction.FORWARD);

        if (RobotConstants.Shoot.USE_DUAL_FLYWHEEL) {
            secondary = hardwareMap.get(DcMotorEx.class, RobotConstants.Names.FLYWHEEL_2);
            secondary.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            secondary.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            // The team's code sets flywheel_2 opposite to Flywheel. RobotConstants matches that:
            // REVERSE_FLYWHEEL = true, REVERSE_FLYWHEEL_2 = false.
            secondary.setDirection(RobotConstants.Shoot.REVERSE_FLYWHEEL_2
                    ? DcMotorSimple.Direction.REVERSE
                    : DcMotorSimple.Direction.FORWARD);
        } else {
            secondary = null;
        }

        Iterator<VoltageSensor> it = hardwareMap.voltageSensor.iterator();
        battery = it.hasNext() ? it.next() : null;

        setPower(0);
        lastCommandNano = System.nanoTime();
    }

    // ==============================================================================================
    // Commands
    // ==============================================================================================

    /** Ask for a flywheel speed in RPM. Call every loop while the flywheel should run. */
    public void setTargetRpm(double rpm) {
        rawMode = false;   // self-heal after setRawPower()
        goalRpm = Range.clip(rpm, 0, RobotConstants.Shoot.MAX_FLYWHEEL_RPM);

        long now = System.nanoTime();
        double dt = (now - lastCommandNano) / 1e9;
        lastCommandNano = now;
        if (dt <= 0 || dt > 0.25) dt = 0.02;   // first or stalled loop

        if (RobotConstants.Shoot.RPM_RAMP_PER_SEC <= 0) {
            commandedRpm = goalRpm;
        } else {
            // Start a ramp from the wheel's real speed, not from 0, so a coasting wheel is not
            // starved of power while the ramp catches up.
            if (commandedRpm <= 0) commandedRpm = Math.max(0, filteredRpm);
            double maxStep = RobotConstants.Shoot.RPM_RAMP_PER_SEC * dt;
            commandedRpm += Range.clip(goalRpm - commandedRpm, -maxStep, maxStep);
        }
        applyControl();
    }

    /** Let the flywheel coast down (power 0, FLOAT). */
    public void idle() {
        goalRpm = 0;
        commandedRpm = 0;
        rawMode = false;
        atSpeedSinceSec = -1;
        setPower(0);
    }

    /** Same as {@link #idle()}: the motors coast. Kept for the callers that use it. */
    public void stop() { idle(); }

    /**
     * BRAKE instead of FLOAT whenever the power is 0: a wheel switched off STOPS in about a second
     * instead of coasting for many. Only the autonomous uses it, for the moments it runs the
     * transfer belt to pull balls in -- a coasting wheel would still fling the top ball out.
     * Put it back to false BEFORE asking for a speed again: with BRAKE on, every moment the
     * controller asks for 0 power would brake the wheel. A new Shooter (every op-mode) is FLOAT.
     */
    public void setBrakeWhenStopped(boolean brake) {
        DcMotor.ZeroPowerBehavior b = brake
                ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT;
        primary.setZeroPowerBehavior(b);
        if (secondary != null) secondary.setZeroPowerBehavior(b);
    }

    /** Raw power to both motors, for tuning OpModes only. Bypasses the controller. */
    public void setRawPower(double p) {
        rawMode = true;
        goalRpm = 0;
        commandedRpm = 0;
        setPower(Range.clip(p, -1, 1));
    }

    /** Leave raw-power mode. The next {@link #setTargetRpm(double)} does this by itself too. */
    public void restoreVelocityMode() {
        rawMode = false;
        setPower(0);
    }

    // ==============================================================================================
    // The loop
    // ==============================================================================================

    /** Read the speed and re-apply the power. Call exactly once per loop, before reading. */
    public void update() {
        long now = System.nanoTime();
        rawRpm = readRpm(primary);

        // EXACTLY the team's ApexTeleOp (2026-12-09, at the team's request): smoothing 0.6 PER
        // LOOP, filteredRPM = FILTER * filteredRPM + (1 - FILTER) * rawRPM.
        double dt = lastSampleNano < 0 ? 0.02 : (now - lastSampleNano) / 1e9;
        if (dt <= 0) dt = 0.001;
        if (dt > 0.25) dt = 0.25;
        double a = RobotConstants.Shoot.RPM_FILTER;
        filteredRpm = a * filteredRpm + (1 - a) * rawRpm;
        lastSampleNano = now;

        // ---- I term: only near the target, never while saturated (no wind-up, no overshoot) --
        if (!rawMode && goalRpm > 0 && commandedRpm > 0 && RobotConstants.Shoot.KI > 0) {
            double err = commandedRpm - filteredRpm;
            boolean pushingIntoLimit = (power >= 1.0 && err > 0) || (power <= 0.0 && err < 0);
            if (Math.abs(err) < RobotConstants.Shoot.I_ZONE_RPM && !pushingIntoLimit) {
                integral += err * dt;
            }
            double maxI = RobotConstants.Shoot.I_MAX_POWER / RobotConstants.Shoot.KI;
            integral = Range.clip(integral, -maxI, maxI);
        } else if (goalRpm <= 0) {
            integral = 0;
        }

        if (!rawMode) applyControl();
    }

    private void applyControl() {
        if (rawMode) return;
        if (goalRpm <= 0 || commandedRpm <= 0) {
            setPower(0);
            return;
        }
        // F: feedforward, scaled by the battery so a sagging battery still gives the same speed.
        lastFf = (RobotConstants.Shoot.KS + RobotConstants.Shoot.KV * commandedRpm)
                * (12.0 / batteryVolts());
        double err = commandedRpm - filteredRpm;
        // P: the team's gain.
        lastP = RobotConstants.Shoot.KP * err;
        // Optional recovery boost (OFF by default -- it caused overshoot, see RobotConstants).
        double band = RobotConstants.Shoot.RECOVER_BAND_RPM;
        if (RobotConstants.Shoot.RECOVERY_BOOST && err > band) {
            lastP = RobotConstants.Shoot.KP * band + RobotConstants.Shoot.KP_RECOVER * (err - band);
        }
        // I: slow clean-up of any steady error.
        lastI = RobotConstants.Shoot.KI * integral;
        setPower(Range.clip(lastFf + lastP + lastI, 0, 1));
    }

    private double integral;
    private double lastFf, lastP, lastI;

    /** Parts of the last power command, for the PIDF tuner: feedforward, P, I. */
    public double getFfPower() { return lastFf; }
    public double getPPower() { return lastP; }
    public double getIPower() { return lastI; }

    /** Forget the I term (e.g. after changing KI in the tuner). */
    public void resetIntegral() { integral = 0; }

    private void setPower(double p) {
        power = p;
        primary.setPower(p);
        if (secondary != null) secondary.setPower(p);
    }

    /** Battery volts, read at most every 100 ms (each read is a trip over the Hub's bus). */
    private double batteryVolts() {
        long now = System.nanoTime();
        // Read every time, unsmoothed, exactly as the team's ApexTeleOp does (battery.getVoltage()
        // in the power formula every loop). Only a junk reading (< 6 V) is ignored.
        if (battery != null) {
            double v = battery.getVoltage();
            if (v > 6) volts = v;
            lastVoltNano = now;
        }
        return volts;
    }

    private static double readRpm(DcMotorEx motor) {
        // getVelocity() with no unit is raw encoder ticks/sec.
        return motor.getVelocity() / RobotConstants.Shoot.FLYWHEEL_TICKS_PER_REV * 60.0;
    }

    // ==============================================================================================
    // Readings
    // ==============================================================================================

    /** The RPM that was asked for. */
    public double getTargetRpm() { return goalRpm; }

    /** The RPM the controller is aiming at now (equals the target unless ramping is on). */
    public double getCommandedRpm() { return commandedRpm; }

    /** Smoothed flywheel speed from the Flywheel motor's encoder. */
    public double getCurrentRpm() {
        // A caller that forgot update() still gets live numbers.
        if (lastSampleNano < 0 || (System.nanoTime() - lastSampleNano) / 1e9 > 0.1) update();
        return filteredRpm;
    }

    /** One unsmoothed reading of the Flywheel encoder, RPM. */
    public double getInstantRpm() { return readRpm(primary); }

    /** Smoothed reading of the Flywheel encoder (the one the control uses). */
    public double getPrimaryRpm() { return filteredRpm; }

    /** flywheel_2's own encoder, for diagnosis only. Often 0: that encoder is not used. */
    public double getSecondaryRpm() { return secondary != null ? readRpm(secondary) : 0; }

    /** Power currently sent to both motors, 0..1. */
    public double getPower() { return power; }

    public double getBatteryVolts() { return batteryVolts(); }

    public double getRpmError() { return goalRpm - getCurrentRpm(); }

    /**
     * True once the wheel has been within {@link RobotConstants.Shoot#RPM_TOLERANCE} of the target
     * continuously for {@link RobotConstants.Shoot#READY_STABLE_SEC} (the team's 60 RPM / 150 ms).
     */
    public boolean isAtSpeed() {
        if (goalRpm <= 0 || rawMode) { atSpeedSinceSec = -1; return false; }
        if (Math.abs(goalRpm - commandedRpm) > RobotConstants.Shoot.RPM_TOLERANCE
                || Math.abs(getRpmError()) > RobotConstants.Shoot.RPM_TOLERANCE) {
            atSpeedSinceSec = -1;
            return false;
        }
        double now = System.nanoTime() / 1e9;
        if (atSpeedSinceSec < 0) atSpeedSinceSec = now;
        return (now - atSpeedSinceSec) >= RobotConstants.Shoot.READY_STABLE_SEC;
    }

    /** Why the flywheel is not reaching its target, or null if nothing looks wrong. */
    public String getFaultText() {
        double now = System.nanoTime() / 1e9;

        // Lots of power, no speed reading: the motor is running blind. Either the Flywheel
        // encoder cable is out, or REVERSE_FLYWHEEL is wrong and it reads backwards.
        boolean blind = goalRpm > 0 && power > 0.5 && filteredRpm < 100;
        if (!blind) {
            noEncoderSinceSec = -1;
        } else {
            if (noEncoderSinceSec < 0) noEncoderSinceSec = now;
            if (now - noEncoderSinceSec >= 2.0) {
                return String.format("NO SPEED READING: power %.2f but %.0f rpm -- check the "
                        + "Flywheel motor's encoder cable", power, filteredRpm);
            }
        }

        // High current at low speed is also a normal spin-up, so it has to HOLD to mean a jam.
        boolean looksJammed = goalRpm > 0
                && getCurrentAmps() > RobotConstants.Shoot.STALL_AMPS
                && Math.abs(filteredRpm) < goalRpm * 0.5;
        if (!looksJammed) {
            jammedSinceSec = -1;
        } else {
            if (jammedSinceSec < 0) jammedSinceSec = now;
            if (now - jammedSinceSec >= RobotConstants.Shoot.JAM_DWELL_SEC) {
                return String.format("JAMMED? %.1f A at only %.0f of %.0f rpm for %.1f s",
                        getCurrentAmps(), filteredRpm, goalRpm, now - jammedSinceSec);
            }
        }
        return null;
    }

    /** Flywheel motor current, amps. */
    public double getCurrentAmps() {
        // A current read is its own trip to the Hub (bulk reads don't include it) and the
        // telemetry asked for it up to twice a loop. 4 times a second is plenty for a jam check.
        long now = System.nanoTime();
        if (lastAmpsNano < 0 || now - lastAmpsNano > 250_000_000L) {
            amps = primary.getCurrent(CurrentUnit.AMPS);
            lastAmpsNano = now;
        }
        return amps;
    }

    private double amps;
    private long lastAmpsNano = -1;
}
