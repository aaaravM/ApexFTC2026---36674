package org.firstinspires.ftc.teamcode.opmodes.autos;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.RobotConstants;

/**
 * {@link TipAuto} for the RED alliance.
 *
 * <h2>Set these three poses from the Pedro visualiser before trusting this</h2>
 * {@link #START} is the one the team already measured, carried over from {@code BasicCompAuto}.
 * <b>{@link #CLEAR} and {@link #PARK} are reasoned, not measured</b>, and they are the two numbers
 * most likely to be wrong here:
 *
 * <ul>
 *   <li>{@code CLEAR} has to be far enough to be out from under the HIVE (G409: do not catch what
 *       a tipping HIVE dumps) <i>and</i> far enough to cross the LEAVE line for its 3 points. If it
 *       is short, nothing errors -- the robot simply does not score LEAVE and may take a penalty
 *       for catching a dumped ball.</li>
 *   <li>{@code PARK} has to be inside the scoring PARK zone. Worth 5 points and trivially checked
 *       against the visualiser.</li>
 * </ul>
 *
 * <p>An 18 in robot's centre must stay at least 9 in from any wall, which is why nothing here uses
 * an x below 9.
 */
@Autonomous(name = "TIP AUTO (Red)", group = "Match", preselectTeleOp = "TeleOp Basic")
public class TipAutoRed extends TipAuto {

    private static final PoseFactory P = PoseFactory.degrees();

    /** Measured: red parking zone, robot flat against the left wall, facing 0 deg. */
    public static final Pose START = P.of(9.4147, 107.2321, 0);

    /** CONFIRM: clear of the HIVE footprint and across the LEAVE line. */
    public static final Pose CLEAR = P.of(9.5, 128.0, 0);

    /** CONFIRM: inside the PARK zone. */
    public static final Pose PARK = P.of(9.4118, 107.414, 0);

    @Override protected Pose startPose() { return START; }
    @Override protected Pose clearPose() { return CLEAR; }
    @Override protected Pose parkPose()  { return PARK; }
    @Override protected RobotConstants.Alliance alliance() { return RobotConstants.Alliance.RED; }
}
