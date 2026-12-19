package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.util.Ballistics;

/**
 * The turret yaw axis, for a turret that has <b>no position sensor of its own</b>.
 *
 * <h2>Read this first: the turret cannot measure itself</h2>
 * The turret is driven by two continuous-rotation servos ({@code turret1}, {@code turret2}) geared
 * into one ring. A CR servo is a <b>velocity</b> actuator with no feedback path out of it, so
 * nothing on this robot reports where the turret is pointing. The previous version of this class
 * assumed a motor encoder and computed {@code getCurrentPosition() / TICKS_PER_RAD}; on the current
 * robot that motor does not exist, so the class threw at construction and took every OpMode that
 * built it down with it.
 *
 * <p>Everything below follows from that one fact, so it is worth being explicit about what replaces
 * the encoder:
 *
 * <ol>
 *   <li><b>Aiming does not need the turret angle at all.</b> The camera is bolted to the turret
 *       ({@code Camera.MOUNTED_ON_TURRET}), so the target's bearing <i>in the camera frame</i> is
 *       already the aiming error. Drive that to zero and the turret is pointed at the target,
 *       whatever angle it happens to sit at. This is the primary loop and it needs no sensor.</li>
 *   <li><b>A dead-reckoned estimate covers everything else.</b> Soft limits, the camera-to-field
 *       transform, and holding aim through a vision dropout all need a number. We integrate the
 *       rate we commanded. It drifts.</li>
 *   <li><b>Vision bounds the drift.</b> When a tag is in view the turret angle is directly
 *       observable: {@code turretAngle = targetBearingInRobotFrame - targetBearingInCameraFrame}.
 *       That is an absolute measurement, and {@link #correctAngleFromVision} folds it in. The
 *       estimate is only ever unbounded while the turret is pointed away from the goal, which is
 *       when its accuracy matters least.</li>
 * </ol>
 *
 * <h2>The direction of the vision relation matters, and it used to be backwards</h2>
 * {@link org.firstinspires.ftc.teamcode.vision.HiveTracker} <i>consumes</i> a turret angle to turn
 * a sighting into a field coordinate. If that angle came from a loop that was itself driven by the
 * field coordinate, the error would have no reference to settle against: turret angle sets the
 * target estimate, the target estimate commands the turret. Hence point 1 above. The camera-frame
 * bearing is the measurement; the turret angle is an output of it, never an input to it.
 *
 * <h2>Two servo options, one class</h2>
 * {@link RobotConstants.Turret#USE_POSITION_SERVOS} picks between them, because the software
 * problem above is mostly a hardware problem:
 *
 * <ul>
 *   <li>{@code CR_SERVO} &mdash; what is on the robot today. Dead reckoning, drift, and no
 *       absolute position on boot.</li>
 *   <li>{@code POSITION_SERVO} &mdash; a goBILDA 5-Turn Dual Mode servo in its default POSITION
 *       mode closes the loop inside the servo against its own potentiometer, so the turret knows
 *       where it is the instant it powers on. No dead reckoning, no homing, no drift. Two of them
 *       cost about $100 and delete this entire file's hardest problem.</li>
 * </ul>
 *
 * If the turret is going to matter to the season, buy the positional servos. The CR path here is
 * written to be genuinely usable in the meantime, not as an argument that the upgrade is optional.
 */
public class Turret {

    /** Which kind of servo is fitted. See {@link RobotConstants.Turret#USE_POSITION_SERVOS}. */
    public enum Mode { CR_SERVO, POSITION_SERVO }

    private final Mode mode;

    // CR_SERVO path.
    private CRServoImplEx cr1, cr2;
    // POSITION_SERVO path.
    private ServoImplEx pos1, pos2;

    private double targetAngleRad;

    /** Dead-reckoned turret angle, robot frame, radians. 0 = straight forward. */
    private double estAngleRad;

    /** Camera-frame bearing error of the target, when vision is live. See {@link #setVisionError}. */
    private double visionErrorRad;
    private long visionErrorNano;

    private double lastAppliedPower;
    /** Inside the stop zone (hysteresis). */
    private boolean holding;
    /** One-shot sweep rate for the next update(), NaN = aim normally. */
    private double scanRateCmd = Double.NaN;
    private double lastRateRadPerSec;
    private long lastNano;
    private boolean pwmEnabled = true;

    // ---- Latency compensation for the camera error ----------------------------------------
    //
    // A camera bearing is ~60-150 ms old by the time we use it, and arrives only ~18 times a
    // second. Driving on it as if it were "now" makes the turret keep correcting an error it has
    // already removed, overshoot, and wobble side to side. So we remember how far the turret and
    // the chassis have turned SINCE the frame was captured and subtract that:
    //     error now = bearing in frame - turret turn since frame - chassis turn since frame
    // These integrals deliberately exclude vision corrections, so they measure motion only.
    private static final int HIST = 96;
    private final long[] histNano = new long[HIST];
    private final double[] histMotion = new double[HIST];
    private final double[] histHeading = new double[HIST];
    private int histCount, histHead;
    private double motionRad;       // integral of the commanded turret rate
    private double headingRad;      // integral of the chassis rotation rate
    private double visionRefMotion, visionRefHeading;

    // Diagnostics.
    private int visionCorrections;
    private double lastVisionResidualRad;

    public Turret(HardwareMap hardwareMap) {
        mode = RobotConstants.Turret.USE_POSITION_SERVOS
                ? Mode.POSITION_SERVO : Mode.CR_SERVO;

        if (mode == Mode.CR_SERVO) {
            cr1 = hardwareMap.get(CRServoImplEx.class, RobotConstants.Names.TURRET_1);
            cr2 = hardwareMap.get(CRServoImplEx.class, RobotConstants.Names.TURRET_2);

            // WITHOUT THIS, 44% OF THE COMMAND RANGE DOES NOTHING.
            //
            // setPower(x) emits a pulse of 1500 + 900*x microseconds, because the SDK's default PWM
            // range is 600-2400 us. The goBILDA Dual Mode servo's continuous band is 1000-2000 us,
            // so it is already at full speed by |power| = 0.556 and the rest of the stick is flat.
            // Every power-to-rate measurement would land in the lower half of the range and any
            // gain tuned against it would be wrong by about 1.8x.
            cr1.setPwmRange(new PwmControl.PwmRange(
                    RobotConstants.Turret.PWM_MIN_US, RobotConstants.Turret.PWM_MAX_US));
            cr2.setPwmRange(new PwmControl.PwmRange(
                    RobotConstants.Turret.PWM_MIN_US, RobotConstants.Turret.PWM_MAX_US));

            cr1.setDirection(RobotConstants.Turret.REVERSE_SERVO_1
                    ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            cr2.setDirection(RobotConstants.Turret.REVERSE_SERVO_2
                    ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        } else {
            pos1 = hardwareMap.get(ServoImplEx.class, RobotConstants.Names.TURRET_1);
            pos2 = hardwareMap.get(ServoImplEx.class, RobotConstants.Names.TURRET_2);
            // The 5-turn servo's full 1800 degrees only appears across 500-2500 us. The SDK's
            // 600-2400 default silently costs 10% of the travel at each end.
            pos1.setPwmRange(new PwmControl.PwmRange(500, 2500));
            pos2.setPwmRange(new PwmControl.PwmRange(500, 2500));
            pos1.setDirection(RobotConstants.Turret.REVERSE_SERVO_1
                    ? com.qualcomm.robotcore.hardware.Servo.Direction.REVERSE
                    : com.qualcomm.robotcore.hardware.Servo.Direction.FORWARD);
            pos2.setDirection(RobotConstants.Turret.REVERSE_SERVO_2
                    ? com.qualcomm.robotcore.hardware.Servo.Direction.REVERSE
                    : com.qualcomm.robotcore.hardware.Servo.Direction.FORWARD);
        }

        lastNano = System.nanoTime();
    }

    // ==============================================================================================
    // Angle estimate
    // ==============================================================================================

    /**
     * Declare the turret to be at {@code angleRad} right now. Call with the turret physically
     * centred, during init.
     *
     * <p>On the CR path this is the <b>only</b> absolute reference the turret gets until vision
     * supplies one, so a turret that starts off-centre starts wrong. A magnetic limit switch at
     * the <i>centre</i> of travel (REV-31-1462, about $16) and a slow sweep onto it would fix that
     * properly; homing at the centre rather than an extreme halves the worst-case sweep and never
     * drives into a hard stop.
     */
    public void zeroAt(double angleRad) {
        estAngleRad = angleRad;
        lastRateRadPerSec = 0;
    }

    public void zeroHere() { zeroAt(0); }

    /** Best estimate of the turret angle, robot frame, radians. 0 = straight forward. */
    public double getAngleRad() { return estAngleRad; }

    public double getAngleDeg() { return Math.toDegrees(estAngleRad); }

    /**
     * Fold an absolute turret-angle measurement into the estimate.
     *
     * <p>The caller derives it from a tag sighting: the target's bearing in the robot frame comes
     * from the stored field estimate plus the Pinpoint heading, the target's bearing in the camera
     * frame comes from the detection, and the difference is where the turret is pointing.
     *
     * <p>Folded in gently rather than snapped, because a single sighting carries the tag solver's
     * noise and any error in the stored field estimate. {@code alpha} around 0.03 converges over a
     * second or so of continuous sightings while ignoring one bad frame.
     *
     * @param measuredAngleRad absolute turret angle implied by this sighting
     * @param alpha            0 ignores the measurement, 1 snaps to it
     */
    public void correctAngleFromVision(double measuredAngleRad, double alpha) {
        double residual = Ballistics.wrapRad(measuredAngleRad - estAngleRad);
        // A residual larger than the mechanical travel is not a correction, it is a bad sighting
        // or a bad field estimate. Folding it in would throw the estimate somewhere it cannot be.
        if (Math.abs(residual) > RobotConstants.Turret.MAX_VISION_RESIDUAL_RAD) return;
        estAngleRad += Range.clip(alpha, 0, 1) * residual;
        lastVisionResidualRad = residual;
        visionCorrections++;
    }

    public int getVisionCorrectionCount() { return visionCorrections; }

    public double getLastVisionResidualDeg() { return Math.toDegrees(lastVisionResidualRad); }

    // ==============================================================================================
    // Commands
    // ==============================================================================================

    /** Command an angle in the ROBOT frame, radians, clamped to the mechanical limits. */
    public void setTargetAngleRad(double angleRad) {
        targetAngleRad = Range.clip(angleRad,
                RobotConstants.Turret.MIN_ANGLE_RAD, RobotConstants.Turret.MAX_ANGLE_RAD);
    }

    /**
     * Command an angle in the FIELD frame; the turret then holds that bearing while the chassis
     * drives and spins around it.
     *
     * <p>Since 2026-12-09 this picks the way round NEAREST to where the turret is now, even if
     * that is past a limit (the turret then parks at the limit, see activeErrorRad). Going the
     * long way round is a FLIP, decided and run by AimController at a fast, steady speed -- the
     * old behaviour crept round at aiming speed and gave up halfway when the HIVE estimate expired.
     */
    public void setTargetFieldAngleRad(double fieldAngleRad, double robotHeadingRad) {
        targetAngleRad = nearestRep(Ballistics.wrapRad(fieldAngleRad - robotHeadingRad));
    }

    public static double softLo() {
        return RobotConstants.Turret.MIN_ANGLE_RAD + RobotConstants.Turret.LIMIT_MARGIN_RAD;
    }

    public static double softHi() {
        return RobotConstants.Turret.MAX_ANGLE_RAD - RobotConstants.Turret.LIMIT_MARGIN_RAD;
    }

    /** The way to write this direction (+/- whole turns) that is nearest the turret now. */
    public double nearestRep(double angleRad) {
        double best = angleRad;
        for (int k = -2; k <= 2; k++) {
            double a = angleRad + k * 2 * Math.PI;
            if (Math.abs(a - estAngleRad) < Math.abs(best - estAngleRad)) best = a;
        }
        return best;
    }

    /**
     * The way to write this direction that lies INSIDE the soft limits, going in direction
     * {@code dir} (+1 left, -1 right) from where the turret is now. NaN if there is none that way.
     * The travel is more than a full turn, so for a flip there always is one.
     */
    public double repInsideToward(double angleRad, int dir) {
        double best = Double.NaN;
        for (int k = -2; k <= 2; k++) {
            double a = angleRad + k * 2 * Math.PI;
            if (a < softLo() || a > softHi()) continue;
            if (Math.signum(a - estAngleRad) != dir) continue;
            if (Double.isNaN(best) || Math.abs(a - estAngleRad) < Math.abs(best - estAngleRad)) best = a;
        }
        return best;
    }

    /**
     * Where the turret has to point to be on target right now, robot frame, nearest way round.
     * From the camera when it is live, otherwise from the commanded angle. May be PAST a limit.
     */
    public double getDesiredAngleRad() {
        if (isVisionFresh() && RobotConstants.Turret.PREFER_VISION_ERROR) {
            return estAngleRad + compensatedVisionError();
        }
        return targetAngleRad;
    }

    /** The target is past a soft limit: the turret is parked at the limit, NOT on target. */
    public boolean isTargetBeyondLimit() {
        double g = getDesiredAngleRad();
        double tol = RobotConstants.Turret.TOLERANCE_RAD;
        return g > softHi() + tol || g < softLo() - tol;
    }

    /**
     * Supply the target's bearing error in the CAMERA frame: positive means the target is to the
     * left of the camera axis and the turret must rotate counter-clockwise.
     *
     * <p>When this is fresh, {@link #update} servos on it directly instead of on
     * {@code target - estimate}, which removes the dead-reckoned estimate from the aiming path
     * entirely. Call it every loop in which vision produced a sighting; stop calling it and the
     * turret falls back to the estimate after {@link RobotConstants.Turret#VISION_FRESH_SEC}.
     */
    /**
     * @param measurementNano when the frame this bearing came from was CAPTURED
     *                        ({@code frameAcquisitionNanoTime}), not when this call was made.
     *                        Stamping the call time instead would keep {@link #isVisionFresh()}
     *                        alive off a value that has not changed: the SDK hands back the same
     *                        detection list for several loops per camera frame, so the watchdog
     *                        would be reset by stale data and the turret would keep driving on a
     *                        frozen error after the tag had actually gone.
     */
    public void setVisionError(double bearingErrorRad, long measurementNano) {
        visionErrorRad = bearingErrorRad;
        visionErrorNano = measurementNano;
        // Where the turret and chassis were when this frame was captured.
        int idx = historyIndexAt(measurementNano);
        if (idx >= 0) {
            visionRefMotion = histMotion[idx];
            visionRefHeading = histHeading[idx];
        } else {
            visionRefMotion = motionRad;
            visionRefHeading = headingRad;
        }
    }

    /** Record the motion integrals now, for latency lookups. */
    private void recordHistory(long now) {
        histHead = (histHead + 1) % HIST;
        histNano[histHead] = now;
        histMotion[histHead] = motionRad;
        histHeading[histHead] = headingRad;
        if (histCount < HIST) histCount++;
    }

    /** Newest sample at or before {@code nano}; the oldest if it is older than all; -1 if none. */
    private int historyIndexAt(long nano) {
        if (histCount == 0) return -1;
        int oldest = histHead;
        for (int i = 0; i < histCount; i++) {
            int k = (histHead - i + HIST) % HIST;
            if (histNano[k] <= nano) return k;
            oldest = k;
        }
        return oldest;
    }

    public boolean isVisionFresh() {
        return (System.nanoTime() - visionErrorNano) / 1e9 < RobotConstants.Turret.VISION_FRESH_SEC;
    }

    /**
     * Expire the stored vision error NOW, so {@link #getDesiredAngleRad} and {@link #update} fall
     * back to the commanded angle on the very next loop instead of waiting out
     * {@link RobotConstants.Turret#VISION_FRESH_SEC}.
     *
     * <p>Needed because {@link #setTargetFieldAngleRad} alone cannot freeze the aim: while vision
     * is fresh the loop servos on {@link #compensatedVisionError()} and never reads
     * {@code targetAngleRad} at all. AimController calls this when it latches a volley lock;
     * without it the "frozen" azimuth is a no-op for the first 0.35 s of every burst, which is
     * most of one.
     */
    public void dropVisionError() {
        visionErrorNano = 0L;
    }

    // ==============================================================================================
    // Control
    // ==============================================================================================

    /**
     * Run one control iteration. Call once per loop, after odometry has updated.
     *
     * @param headingVelRad chassis rotation rate, rad/s CCW, from the Pinpoint
     */
    public void update(double headingVelRad) {
        long now = System.nanoTime();
        double dt = (now - lastNano) / 1e9;
        lastNano = now;
        // A SANITY CLAMP, NOT A STALL GUARD. The old code replaced any dt over 0.25 s with 0.02,
        // which threw away integration during exactly the events where it matters most: a CR servo
        // holds its last commanded pulse width until it is given another, so a long loop is when
        // the turret is definitely still slewing and the code definitely is not watching. A 0.4 s
        // hiccup moves the turret up to 15 degrees while crediting the estimate 0.77 -- over 14
        // degrees of error from one event, half the MAX_VISION_RESIDUAL_RAD budget, and one more
        // hiccup from being unrecoverable.
        if (dt < 0) dt = 0;
        if (dt > 1.0) dt = 1.0;

        if (mode == Mode.POSITION_SERVO) {
            updatePositionServo();
            return;
        }

        // INTEGRATE WHAT WAS ACTUALLY LATCHED during the interval that just elapsed -- before
        // computing the new command, not after. The servos held lastRateRadPerSec for all of dt.
        estAngleRad += lastRateRadPerSec * dt;
        motionRad += lastRateRadPerSec * dt;
        headingRad += headingVelRad * dt;
        recordHistory(now);

        if (!pwmEnabled) {
            // PWM off stops the servos immediately; unlike a motor set to FLOAT nothing coasts,
            // so zeroing the latched rate here is correct and the estimate stays valid.
            lastAppliedPower = 0;
            lastRateRadPerSec = 0;
            return;
        }

        double error = activeErrorRad();

        // ---- P on position, producing a RATE ------------------------------------------------
        //
        // A CR servo is a velocity actuator, so the natural output of a position loop is a rate,
        // not a power. Working in rad/s also makes the rotation feedforward below exact instead of
        // a gain to tune.
        //
        // No integral term: with no position feedback an integrator accumulates against a
        // fabricated error, and against a hard stop it winds up with nothing to unwind it. No
        // derivative on the vision path either -- see the note in update's companion below.
        //
        // HYSTERESIS (from the team's working TurretAutoAim): stop once inside TOLERANCE, and do
        // not move again until the error passes RESUME. A single threshold makes the turret
        // chatter on it -- every camera frame's noise flips it between "move" and "stop".
        double rate;
        boolean scanning = !Double.isNaN(scanRateCmd);
        if (scanning) {
            // Searching / flipping: a steady speed, slow enough for the camera to catch the tags.
            holding = false;
            rate = scanRateCmd;
            scanRateCmd = Double.NaN;
        } else {
            double absErr = Math.abs(error);
            if (holding && absErr < RobotConstants.Turret.RESUME_RAD) {
                rate = 0;
            } else if (absErr <= RobotConstants.Turret.TOLERANCE_RAD) {
                holding = true;
                rate = 0;
            } else {
                holding = false;
                rate = Range.clip(RobotConstants.Turret.KP_RATE * error,
                        -RobotConstants.Turret.AIM_MAX_RATE_RAD_S,
                        RobotConstants.Turret.AIM_MAX_RATE_RAD_S);
            }
        }

        // ---- Cancel chassis rotation, exactly ----------------------------------------------
        //
        // To hold a field bearing while the chassis rotates CCW at w rad/s, the turret must rotate
        // CW at w rad/s. In rate space that is exactly -w: there is no gain here to get wrong,
        // which is the quiet advantage of commanding rate rather than power. The old KV constant
        // existed only to convert this into a power and is no longer needed.
        //
        // The rate comes from the Pinpoint's fused IMU at 1500 Hz. It is also the velocity term for
        // the loop: never differentiate the vision bearing, which arrives at camera rate and is
        // held constant between frames, so a 50 Hz loop differentiating it sees a staircase --
        // spikes on frame boundaries, zero in between.
        // NOT dead-banded, on purpose. A 3 deg/s dead band was added on 2026-12-15 to pre-empt
        // parked-robot IMU noise commanding exactly KS with an alternating sign (real motion at
        // KS = 0.180, harmless buzz at the old 0.129) and REVERTED the same day: KS = 0.180 is
        // already committed and scoring, the team is not reporting twitch on it, and this is the
        // aiming path that works. Add it back only if twitch actually shows up, as a single change
        // with a T22 knob so it can be dialled on the field instead of guessed at here.
        rate += -headingVelRad;

        rate = Range.clip(rate, -RobotConstants.Turret.MAX_RATE_RAD_S,
                RobotConstants.Turret.MAX_RATE_RAD_S);

        double power = rateToPower(rate);

        // ---- Soft limits -------------------------------------------------------------------
        //
        // These guard a dead-reckoned number, so they are approximate by construction. Hence the
        // margin, and hence the recommendation of a real sensor: a wire-wrap failure on a turret
        // carrying a camera is not recoverable, and with no feedback the code cannot even detect
        // that it has over-travelled.
        double margin = RobotConstants.Turret.LIMIT_MARGIN_RAD;
        if (estAngleRad <= RobotConstants.Turret.MIN_ANGLE_RAD + margin && power < 0) power = 0;
        if (estAngleRad >= RobotConstants.Turret.MAX_ANGLE_RAD - margin && power > 0) power = 0;

        double cap = scanning ? scanMaxPower : RobotConstants.Turret.MAX_POWER;
        power = Range.clip(power, -cap, cap);

        // RAMP (from the team's working TurretAutoAim): speeding up or reversing is limited per
        // loop so it never jerks; slowing down and stopping are always instant.
        if (power != 0 && (Math.abs(power) > Math.abs(lastAppliedPower)
                || Math.signum(power) != Math.signum(lastAppliedPower))) {
            double r = RobotConstants.Turret.RAMP_PER_LOOP;
            power = Range.clip(power, lastAppliedPower - r, lastAppliedPower + r);
        }

        cr1.setPower(power);
        cr2.setPower(power);
        lastAppliedPower = power;

        // Latch the rate the APPLIED power should produce -- not the rate we asked for, so that
        // clamping and the limit guard above are reflected. It is integrated at the TOP of the
        // next update(), over the interval it was actually held for.
        lastRateRadPerSec = powerToRate(power);
    }

    private void updatePositionServo() {
        double clamped = Range.clip(targetAngleRad,
                RobotConstants.Turret.MIN_ANGLE_RAD, RobotConstants.Turret.MAX_ANGLE_RAD);
        double pos = Range.clip(
                RobotConstants.Turret.POS_SERVO_CENTRE
                        + clamped / RobotConstants.Turret.POS_SERVO_RAD_PER_UNIT,
                0, 1);
        pos1.setPosition(pos);
        pos2.setPosition(pos);
        // The servo closes its own loop against its internal pot, so the commanded angle IS the
        // angle to within the servo's own accuracy. No integration, nothing to drift.
        estAngleRad = clamped;
    }

    /**
     * The error the loop is actually acting on: the camera-frame bearing when vision is fresh,
     * otherwise the dead-reckoned difference from the commanded angle.
     */
    private double activeErrorRad() {
        // Past a limit: aim at the limit and wait there. Going round the other way is a FLIP,
        // run by AimController.
        double goal = Range.clip(getDesiredAngleRad(), softLo(), softHi());
        return goal - estAngleRad;
    }

    /**
     * Camera bearing, latency-compensated: take off what the turret and chassis have turned since
     * the frame. Both turning CCW shrink a target-to-the-left (positive) error.
     */
    private double compensatedVisionError() {
        return visionErrorRad
                - (motionRad - visionRefMotion)
                - (headingRad - visionRefHeading);
    }

    // ==============================================================================================
    // Power <-> rate
    // ==============================================================================================

    /**
     * Convert a desired rate into a servo power, compensating the static-friction deadband.
     *
     * <p>Below {@link RobotConstants.Turret#KS} the turret does not move at all: the servo's own
     * output is small next to the static friction of a high-reduction gearbox. A plain
     * proportional loop therefore parks a degree or two short of the setpoint and stays there.
     * Adding the floor is the standard fix and is why the term exists.
     */
    private double rateToPower(double rateRadPerSec) {
        // COMMAND ZERO FOR RATES TOO SMALL TO BE WORTH BREAKING STICTION FOR.
        //
        // The old epsilon was 1e-6, six orders of magnitude below the noise floor of the quantity
        // being tested. Inside the error deadzone the P term is zero but the rotation feedforward
        // still contributes -headingVelRad, and the Pinpoint's heading rate is never exactly zero:
        // IMU bias and noise give a few tenths of a degree per second on a parked robot. Those
        // rates were landing just above the epsilon, so KS -- by definition the smallest power
        // that breaks stiction -- was applied to them, holding BOTH servos at their breakaway
        // threshold with the sign flipping at loop rate as the noise sign flipped.
        //
        // That is a continuous audible buzz, needless current, and a slow random walk in the
        // dead-reckoned angle, for most of a match.
        if (Math.abs(rateRadPerSec) < RobotConstants.Turret.MIN_RATE_RAD_S) return 0;
        double frac = Math.min(1.0,
                Math.abs(rateRadPerSec) / RobotConstants.Turret.RATE_AT_FULL_RAD_S);
        double mag = RobotConstants.Turret.KS + (1.0 - RobotConstants.Turret.KS) * frac;
        return Math.copySign(mag, rateRadPerSec);
    }

    /** Inverse of {@link #rateToPower}, for dead reckoning. */
    private double powerToRate(double power) {
        double mag = Math.abs(power);
        if (mag <= RobotConstants.Turret.KS) return 0;
        double frac = (mag - RobotConstants.Turret.KS) / (1.0 - RobotConstants.Turret.KS);
        return Math.copySign(frac * RobotConstants.Turret.RATE_AT_FULL_RAD_S, power);
    }

    // ==============================================================================================
    // State
    // ==============================================================================================

    /** True while parked in the stop zone -- for the tuner screen. */
    public boolean isHolding() { return holding; }

    /** On target: inside the stop zone (and, while parked there, until it drifts past RESUME). */
    public boolean isOnTarget() {
        if (isTargetBeyondLimit()) return false;   // parked at a limit, pointing short of it
        double e = Math.abs(activeErrorRad());
        return holding ? e < RobotConstants.Turret.RESUME_RAD : e < RobotConstants.Turret.TOLERANCE_RAD;
    }

    /**
     * Sweep at this rate (rad/s, + = left) on the NEXT update() instead of aiming. Used while
     * searching for the HIVE. Soft limits, ramp and the chassis-rotation feedforward still apply.
     */
    public void commandScanRate(double rateRadPerSec) {
        scanRateCmd = rateRadPerSec;
        scanMaxPower = RobotConstants.Turret.MAX_POWER;
    }

    /** Same, with its own power cap: a flip or full sweep needs more than MAX_POWER allows. */
    public void commandScanRate(double rateRadPerSec, double maxPower) {
        scanRateCmd = rateRadPerSec;
        scanMaxPower = maxPower;
    }

    private double scanMaxPower = RobotConstants.Turret.MAX_POWER;

    public double getErrorDeg() { return Math.toDegrees(activeErrorRad()); }

    public double getTargetAngleDeg() { return Math.toDegrees(targetAngleRad); }

    public double getAppliedPower() { return lastAppliedPower; }

    public double getRateDegPerSec() { return Math.toDegrees(lastRateRadPerSec); }

    /**
     * The rate currently latched into the servos, rad/s. Pass this to
     * {@link org.firstinspires.ftc.teamcode.vision.HiveTracker#update} so it can back-propagate
     * the turret angle to the frame's capture time.
     */
    public double getRateRadPerSec() { return lastRateRadPerSec; }

    public Mode getMode() { return mode; }

    /**
     * Stop driving the turret and release PWM.
     *
     * <p>Releasing is better than holding neutral on the CR path. Two servos' real stop points
     * never match exactly, so at "zero power" they creep against each other, draw current, and
     * corrupt the angle estimate while supposedly parked. The gearbox holds the turret
     * mechanically. Unlike a motor set to FLOAT, nothing coasts, so the estimate stays valid
     * across the disable.
     */
    public void stop() {
        if (mode == Mode.CR_SERVO) {
            cr1.setPower(0);
            cr2.setPower(0);
            cr1.setPwmDisable();
            cr2.setPwmDisable();
        } else {
            pos1.setPwmDisable();
            pos2.setPwmDisable();
        }
        pwmEnabled = false;
        lastAppliedPower = 0;
        lastRateRadPerSec = 0;
    }

    /** Re-enable PWM. Call before the first aim command after a {@link #stop()}. */
    public void enable() {
        if (mode == Mode.CR_SERVO) {
            cr1.setPwmEnable();
            cr2.setPwmEnable();
        } else {
            pos1.setPwmEnable();
            pos2.setPwmEnable();
        }
        pwmEnabled = true;
        lastNano = System.nanoTime();
    }

    public boolean isEnabled() { return pwmEnabled; }

    /** Direct power to both servos, for the calibration OpMode only. Bypasses the limit guard. */
    public void setRawPower(double power) {
        if (mode != Mode.CR_SERVO) return;
        if (!pwmEnabled) enable();
        long now = System.nanoTime();
        double dt = (now - lastNano) / 1e9;
        lastNano = now;
        if (dt < 0) dt = 0;
        if (dt > 1.0) dt = 1.0;
        // Same ordering as update(): integrate what was held, then latch the new rate. Keeping the
        // two paths identical matters because a calibration OpMode alternates between them.
        estAngleRad += lastRateRadPerSec * dt;
        motionRad += lastRateRadPerSec * dt;
        recordHistory(now);

        double p = Range.clip(power, -1, 1);
        cr1.setPower(p);
        cr2.setPower(p);
        lastAppliedPower = p;
        lastRateRadPerSec = powerToRate(p);
    }

    /** One line for driver telemetry. */
    public String getStatusText() {
        return String.format("%s est %+.1fdeg tgt %+.1fdeg err %+.1fdeg pwr %+.2f %s",
                mode == Mode.CR_SERVO ? "CR" : "POS",
                getAngleDeg(), getTargetAngleDeg(), getErrorDeg(), lastAppliedPower,
                isVisionFresh() ? "VISION" : "dead-reckon");
    }
}
