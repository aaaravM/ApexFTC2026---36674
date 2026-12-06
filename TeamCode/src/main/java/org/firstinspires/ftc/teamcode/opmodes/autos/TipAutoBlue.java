package org.firstinspires.ftc.teamcode.opmodes.autos;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.RobotConstants;

/**
 * {@link TipAuto} for the BLUE alliance.
 *
 * <h2>Every pose here is a MIRROR, not a measurement</h2>
 * These are {@link TipAutoRed}'s poses reflected about the field's centre line, {@code y = 72} on
 * a 144 in field: {@code y -> 144 - y}, heading unchanged for a robot that starts facing along +X.
 *
 * <p><b>Drive this on the practice field before a match.</b> A mirror is only correct if the field
 * really is symmetric about that axis and if the red poses were right to begin with, and neither
 * is something to find out during a match. Nothing here can error -- a bad mirror just drives to
 * the wrong place confidently.
 *
 * <p>Note also that {@code RobotConstants.Hive.NOMINAL_FIELD_Y} is <b>not</b> mirrored: it is a
 * single constant shared by both alliances, so on blue the init pre-aim points at the red HIVE's
 * nominal position and the turret has further to slew before vision corrects it. Harmless, but if
 * the blue turret is slow to acquire, that is why.
 */
@Autonomous(name = "TIP AUTO (Blue)", group = "Match", preselectTeleOp = "TeleOp Basic")
public class TipAutoBlue extends TipAuto {

    private static final PoseFactory P = PoseFactory.degrees();

    /** Field length, inches. Mirror axis is half this. */
    private static final double FIELD = 144.0;

    private static Pose mirror(Pose red) {
        return P.of(red.x(), FIELD - red.y(), Math.toDegrees(red.heading()));
    }

    @Override protected Pose startPose() { return mirror(TipAutoRed.START); }
    @Override protected Pose clearPose() { return mirror(TipAutoRed.CLEAR); }
    @Override protected Pose parkPose()  { return mirror(TipAutoRed.PARK); }
    @Override protected RobotConstants.Alliance alliance() { return RobotConstants.Alliance.BLUE; }
}
