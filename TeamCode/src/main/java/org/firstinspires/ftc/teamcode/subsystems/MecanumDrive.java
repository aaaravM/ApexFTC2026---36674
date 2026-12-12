package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.util.Ballistics;

/**
 * Mecanum drivetrain, with robot-centric and field-centric modes.
 *
 * <p>The wheel mixing matches the SDK's own samples and the Pinpoint's convention:
 * <b>+x forward, +y strafe left, +yaw counter-clockwise</b>. Keeping one convention across the
 * whole codebase is the single cheapest way to avoid sign bugs.
 */
public class MecanumDrive {

    private final DcMotorEx frontLeft, frontRight, backLeft, backRight;

    public MecanumDrive(HardwareMap hardwareMap) {
        frontLeft  = hardwareMap.get(DcMotorEx.class, RobotConstants.Names.FRONT_LEFT);
        frontRight = hardwareMap.get(DcMotorEx.class, RobotConstants.Names.FRONT_RIGHT);
        backLeft   = hardwareMap.get(DcMotorEx.class, RobotConstants.Names.BACK_LEFT);
        backRight  = hardwareMap.get(DcMotorEx.class, RobotConstants.Names.BACK_RIGHT);

        frontLeft.setDirection(dir(RobotConstants.Drive.REVERSE_FRONT_LEFT));
        frontRight.setDirection(dir(RobotConstants.Drive.REVERSE_FRONT_RIGHT));
        backLeft.setDirection(dir(RobotConstants.Drive.REVERSE_BACK_LEFT));
        backRight.setDirection(dir(RobotConstants.Drive.REVERSE_BACK_RIGHT));

        // Brake when the stick is released. On a shooting robot this matters more than usual:
        // coasting to a stop means the odometry velocity is still non-zero when the driver thinks
        // the robot has stopped, so the turret keeps applying a lead it no longer needs.
        for (DcMotorEx m : all()) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    private DcMotorEx[] all() { return new DcMotorEx[]{frontLeft, frontRight, backLeft, backRight}; }

    private static DcMotorSimple.Direction dir(boolean reversed) {
        return reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
    }

    /**
     * Robot-centric drive. Forward is whichever way the robot is facing.
     *
     * @param x   forward, -1..1
     * @param y   strafe left, -1..1
     * @param yaw counter-clockwise, -1..1
     */
    public void driveRobotCentric(double x, double y, double yaw) {
        double frontLeftPower  = x - y - yaw;
        double frontRightPower = x + y + yaw;
        double backLeftPower   = x + y - yaw;
        double backRightPower  = x - y + yaw;

        // Scale all four down together if any exceeds 1, so the direction of travel is preserved.
        double max = Math.max(Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower)),
                              Math.max(Math.abs(backLeftPower), Math.abs(backRightPower)));
        if (max > 1.0) {
            frontLeftPower  /= max;
            frontRightPower /= max;
            backLeftPower   /= max;
            backRightPower  /= max;
        }

        frontLeft.setPower(frontLeftPower);
        frontRight.setPower(frontRightPower);
        backLeft.setPower(backLeftPower);
        backRight.setPower(backRightPower);
    }

    /**
     * Field-centric drive: pushing the stick away from the driver moves the robot away from the
     * driver, whatever way the robot happens to be facing.
     *
     * <p>This is close to mandatory for a turret robot. The whole point of a turret is that the
     * chassis no longer has to point at the goal, so the driver should not have to think about
     * which way the chassis points either.
     *
     * @param fieldX field-forward, -1..1
     * @param fieldY field-left, -1..1
     * @param yaw    counter-clockwise, -1..1
     * @param headingRad current heading from odometry
     */
    public void driveFieldCentric(double fieldX, double fieldY, double yaw, double headingRad) {
        // Rotate the requested field-frame motion into the robot frame.
        double cos = Math.cos(-headingRad);
        double sin = Math.sin(-headingRad);
        double robotX = fieldX * cos - fieldY * sin;
        double robotY = fieldX * sin + fieldY * cos;
        driveRobotCentric(robotX, robotY, yaw);
    }

    /**
     * Field-centric drive with the heading held at a target by a P controller. Use it when you want
     * the chassis square to the field while the turret does the aiming, or to hold a heading that
     * keeps the camera pointed at the HIVE.
     */
    public void driveFieldCentricWithHeadingLock(double fieldX, double fieldY,
                                                 double targetHeadingRad,
                                                 double currentHeadingRad) {
        double error = Ballistics.wrapRad(targetHeadingRad - currentHeadingRad);
        double yaw = Range.clip(error * RobotConstants.Drive.HEADING_LOCK_KP,
                -RobotConstants.Drive.HEADING_LOCK_MAX, RobotConstants.Drive.HEADING_LOCK_MAX);
        driveFieldCentric(fieldX, fieldY, yaw, currentHeadingRad);
    }

    public void stop() { driveRobotCentric(0, 0, 0); }

    // =============================================================================================
    // Heading hold
    // =============================================================================================

    private boolean holdArmed;
    private double holdTargetRad, holdI;
    private long lastHoldNano, lastTranslateNano;
    private boolean holdHealthy = true;

    /** Forget any held heading and clear the integrator. Call from start(). */
    public void resetHeadingHold() {
        holdArmed = false;
        holdI = 0;
        lastHoldNano = 0;
        lastTranslateNano = 0;
    }

    /** True while the hold owns the yaw axis. */
    public boolean isHoldingHeading() { return holdArmed; }

    /** The heading being held, radians, or NaN when not holding. */
    public double getHoldTargetRad() { return holdArmed ? holdTargetRad : Double.NaN; }

    /** False once the caller has reported the pose source unusable. */
    public boolean isHoldHealthy() { return holdHealthy; }

    /**
     * One line of driver-facing text for what the hold is doing, and why if it is doing nothing.
     *
     * <p>The three "not holding" cases are kept distinct on purpose. A dead Pinpoint disables the
     * hold silently, and that is precisely the state a driver needs to be told about -- the robot
     * goes back to veering and nothing else on the screen says so.
     */
    public String getHoldText(double headingRad) {
        if (!holdHealthy) return "OFF -- PINPOINT FAULT (driving open loop, expect veer)";
        if (!holdArmed) return "off (driver turning, or parked)";
        return String.format("%+6.1f deg  err %+5.1f deg",
                Math.toDegrees(holdTargetRad),
                Math.toDegrees(Ballistics.wrapRad(holdTargetRad - headingRad)));
    }

    /**
     * The yaw command, holding the heading whenever the driver's turn stick is released.
     *
     * <p>Feed the result to {@link #driveRobotCentric} or {@link #driveFieldCentric} IN PLACE OF
     * the turn stick. It belongs in both modes, because the veer happens inside
     * {@code driveRobotCentric} and both modes funnel through it.
     *
     * @param turnStick     the SHAPED turn stick -- exactly 0 inside the deadband
     * @param turnScale     slow-mode scale, applied to the driver's turn only, never to the hold
     * @param headingRad    the RAW Pinpoint heading, not the field-centric relative one: the held
     *                      target has to survive a press of the field-forward reset, and it does
     *                      only if both live in the same frame
     * @param headingVelRad measured yaw rate, rad/s CCW
     * @param translating   true when the driver is asking for any translation
     * @param poseHealthy   false if the pose source is unusable; the stick is then passed through
     */
    public double headingHoldYaw(double turnStick, double turnScale,
                                 double headingRad, double headingVelRad,
                                 boolean translating, boolean poseHealthy) {
        holdHealthy = poseHealthy;
        if (!poseHealthy) {
            // Never servo on a dead sensor. Hand the axis back to the driver.
            resetHeadingHold();
            holdHealthy = false;
            return turnStick * turnScale;
        }

        long now = System.nanoTime();
        double dt = (lastHoldNano == 0) ? 0 : (now - lastHoldNano) / 1e9;
        lastHoldNano = now;
        if (dt > 0.25) dt = 0;          // a stalled loop must not take one giant integral step
        if (translating) lastTranslateNano = now;

        // 1. THE DRIVER IS TURNING. His stick wins outright, and the integrator is cleared: a
        //    bias learnt before the turn is not valid after it.
        if (turnStick != 0) {
            holdArmed = false;
            holdI = 0;
            return turnStick * turnScale;
        }

        // 2. NOBODY IS DRIVING. Do not servo a parked robot. BRAKE already holds it, and a live
        //    heading loop on a stationary robot is mystery motion plus wasted current -- and yaw
        //    the turret has to cancel while the gunner is lining up a shot.
        boolean driving = translating || (lastTranslateNano != 0
                && now - lastTranslateNano < (long) (RobotConstants.Drive.HOLD_GRACE_SEC * 1e9));
        if (!driving) {
            holdArmed = false;
            holdI = 0;
            return 0;
        }

        // 3. RELEASED MID-TURN. Do NOT latch the heading here -- that is the snap-back everyone
        //    hates. Wait for the spin to decay and latch wherever the robot actually ends up.
        if (!holdArmed) {
            if (Math.abs(headingVelRad) > RobotConstants.Drive.HOLD_CAPTURE_RATE_RAD_S) {
                return Range.clip(-RobotConstants.Drive.HOLD_BRAKE_KD * headingVelRad,
                        -RobotConstants.Drive.HOLD_MAX, RobotConstants.Drive.HOLD_MAX);
            }
            holdTargetRad = headingRad;
            holdI = 0;
            holdArmed = true;
        }

        // 4. HOLDING.
        double error = Ballistics.wrapRad(holdTargetRad - headingRad);

        // SHOVED OR PINNED: stop fighting and adopt the new heading, so the robot never pushes
        // back for the length of a contact and never spins back when the contact ends.
        if (Math.abs(error) > RobotConstants.Drive.HOLD_BAIL_RAD) {
            holdTargetRad = headingRad;
            holdI = 0;
            return 0;
        }

        holdI = Range.clip(holdI + RobotConstants.Drive.HOLD_KI * error * dt,
                -RobotConstants.Drive.HOLD_I_MAX, RobotConstants.Drive.HOLD_I_MAX);
        double yaw = RobotConstants.Drive.HOLD_KP * error + holdI
                - RobotConstants.Drive.HOLD_KD * headingVelRad;
        return Range.clip(yaw, -RobotConstants.Drive.HOLD_MAX, RobotConstants.Drive.HOLD_MAX);
    }

    /**
     * Deadband, then the response curve {@link RobotConstants.Drive#STICK_CURVE}.
     *
     * <p>The deadband is RESCALED (2026-12-09): output starts at 0 right at the deadband edge and
     * still reaches 1 at full stick. Before, the first 5% of stick did nothing and the next push
     * jumped. And the curve used to be squared, so half stick gave only a quarter of the power:
     * small pushes felt like the robot was slow to respond. 1.5 is the new default.
     */
    public static double shapeStick(double raw) {
        double db = RobotConstants.Drive.STICK_DEADBAND;
        double a = Math.abs(raw);
        if (a < db) return 0;
        double t = Math.min(1.0, (a - db) / (1.0 - db));
        return Math.copySign(Math.pow(t, RobotConstants.Drive.STICK_CURVE), raw);
    }
}
