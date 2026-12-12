package org.firstinspires.ftc.teamcode.subsystems;

/**
 * Whatever is answering "where is the robot and how fast is it moving" this OpMode.
 *
 * <h2>Why this interface has to exist</h2>
 * There are two implementations and <b>constructing the wrong one corrupts the robot's pose</b>,
 * silently:
 *
 * <ul>
 *   <li>{@link Odometry} talks to the goBILDA Pinpoint directly. Use it in an OpMode that does
 *       <b>not</b> build a Pedro {@code Follower}.</li>
 *   <li>{@link PedroOdometry} is a read-only view over the {@code Follower}'s own localizer. Use
 *       it in <b>any</b> OpMode that builds a Follower -- which means every autonomous.</li>
 * </ul>
 *
 * <p>The trap: {@code hardwareMap.get()} returns the <i>same cached device object</i> for the
 * Pinpoint either way. So an auto that builds a Follower and then also constructs
 * {@code Odometry} gets a constructor that calls {@code resetPosAndIMU()} on the very Pinpoint
 * Pedro is following, zeroing the pose mid-path, and an {@code update()} that polls the device a
 * second time each loop, halving the effective odometry rate. Neither failure raises anything:
 * the robot simply drives to the wrong places.
 *
 * <p>Before this interface, {@link org.firstinspires.ftc.teamcode.AimController} and
 * {@link org.firstinspires.ftc.teamcode.vision.HiveTracker} both named {@code Odometry}
 * concretely, so the entire aiming stack could only be used in the one situation where it must
 * not be. Depending on the interface instead is what lets an autonomous aim and shoot at all.
 */
public interface PoseSource {

    /** A pose with the timestamp it was true at. */
    final class TimedPose {
        public final long nanoTime;
        public final double x, y, headingRad;

        public TimedPose(long nanoTime, double x, double y, double headingRad) {
            this.nanoTime = nanoTime;
            this.x = x;
            this.y = y;
            this.headingRad = headingRad;
        }
    }

    /** Call once per loop, near the top, before anything that reads a pose. */
    void update();

    double getX();

    double getY();

    double getHeadingRad();

    double getHeadingDeg();

    /** Field-frame velocity, inches/sec. */
    double getFieldVelX();

    double getFieldVelY();

    double getRobotVelForward();

    double getRobotVelLeft();

    double getSpeed();

    /** Chassis rotation rate, rad/s CCW. From the Pinpoint's fused IMU. */
    double getHeadingVelRad();

    /**
     * Field +X acceleration, in/s^2.
     *
     * <p>Declared on the interface with NO default deliberately. A default of 0 here would make
     * the acceleration lead silently vanish in autonomous (which runs on PedroOdometry) while
     * working in TeleOp -- the kind of difference that reads as "the auto just misses" and takes
     * a season to find.
     */
    double getFieldAccelX();

    /** Field +Y acceleration, in/s^2. See {@link #getFieldAccelX()}. */
    double getFieldAccelY();

    /**
     * The pose as it was at {@code nanoTime}, interpolated from stored history.
     *
     * <p>This is what makes vision usable: a camera frame is 30-100 ms old by the time it is
     * processed, so a detection must be paired with the pose from when the shutter opened, not the
     * pose now. At 60 in/s, "now" is up to 6 inches wrong.
     */
    TimedPose getPoseAt(long nanoTime);

    String getStatusText();

    boolean isHealthy();
}
