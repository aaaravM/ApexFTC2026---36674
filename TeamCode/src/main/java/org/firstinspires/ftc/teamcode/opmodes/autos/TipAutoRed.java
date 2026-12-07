package org.firstinspires.ftc.teamcode.opmodes.autos;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.RobotConstants;

/**
 * {@link TipAuto} for the RED alliance.
 *
 * <h2>One measured number, one choice</h2>
 * {@link #START} is the pose the team already measured, carried over from {@code BasicCompAuto}.
 * Everything else is derived from it: {@code clearPose()} strafes {@link #CLEAR_OFFSET_Y_IN} along
 * field Y and {@code parkPose()} returns to START.
 *
 * <p>That is on purpose. Absolute coordinates for "clear" and "park" would be two more numbers
 * nobody has driven, and a wrong one does not error -- it puts the robot in a wall or outside the
 * parking zone with complete confidence. Expressed as an offset, they inherit whatever accuracy
 * START has, and the only thing left to judge is a distance.
 *
 * <h2>The one thing to check on the field</h2>
 * Is {@link #CLEAR_OFFSET_Y_IN} far enough? It has to do two jobs: get the robot out from under
 * the HIVE before the tipped CELL dumps its contents (G409 forbids catching them) and cross the
 * LEAVE line for 3 points. If it is short, nothing breaks -- you just do not score LEAVE, and may
 * take a penalty for a ball landing on the robot. Drive it once and watch.
 */
@Autonomous(name = "TIP AUTO (Red)", group = "Match", preselectTeleOp = "TeleOp Basic")
public class TipAutoRed extends TipAuto {

    /** MEASURED: red parking zone, robot flat against the left wall, facing 0 deg. */
    public static final Pose START = POSES.of(9.4147, 107.2321, 0);

    /**
     * Strafe this far along field +Y to clear the HIVE and LEAVE. 22 in is a little over one
     * tile. Positive moves away from the HIVE side for red.
     */
    public static final double CLEAR_OFFSET_Y_IN = 22.0;

    @Override protected Pose startPose() { return START; }
    @Override protected double clearOffsetYIn() { return CLEAR_OFFSET_Y_IN; }
    @Override protected RobotConstants.Alliance alliance() { return RobotConstants.Alliance.RED; }
}
