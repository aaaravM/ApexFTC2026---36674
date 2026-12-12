package org.firstinspires.ftc.teamcode.opmodes.autos;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.RobotConstants;

/**
 * {@link TipAuto} for the BLUE alliance.
 *
 * <h2>This is a MIRROR, not a measurement</h2>
 * The start pose is {@link TipAutoRed#START} reflected about the field's centre line,
 * {@code y = 72} on a 144 in field: {@code y -> 144 - y}, heading unchanged for a robot that
 * starts facing along +X. The clear offset flips sign with it, since "away from the HIVE" is the
 * other direction on this side.
 *
 * <p><b>Drive it on the practice field before a match.</b> A mirror is only right if the field is
 * genuinely symmetric about that axis and if the red pose was right to begin with. Nothing here
 * can error; a bad mirror just drives somewhere wrong, confidently.
 *
 * <p>If it turns out to be off, replace {@link #startPose()} with a measured pose rather than
 * adjusting the mirror -- a measured number is worth more than a corrected derivation.
 *
 * <h2>Known asymmetry, and why it no longer matters much</h2>
 * {@code RobotConstants.Hive.NOMINAL_FIELD_Y} is a single constant shared by both alliances, so on
 * blue the init pre-aim points toward the red HIVE's nominal position. That used to mean the blue
 * turret might never acquire. It now only means the search sweep starts further away: the sweep is
 * centred on the pre-aim and covers 45 degrees either side, and vision takes over the moment a
 * cluster appears. Alliance filtering in {@code HiveTracker} makes sure it locks onto ours.
 */
@Autonomous(name = "TIP AUTO (Blue)", group = "Match", preselectTeleOp = "TeleOp Basic")
public class TipAutoBlue extends TipAuto {

    /** Field length, inches. The mirror axis is half this. */
    private static final double FIELD = 144.0;

    @Override
    protected Pose startPose() {
        return POSES.of(TipAutoRed.START.x(),
                FIELD - TipAutoRed.START.y(),
                Math.toDegrees(TipAutoRed.START.heading()));
    }

    @Override
    protected double hiveNominalY() {
        return FIELD - RobotConstants.Hive.NOMINAL_FIELD_Y;
    }

    @Override
    protected double clearOffsetYIn() {
        return -TipAutoRed.CLEAR_OFFSET_Y_IN;
    }

    @Override protected RobotConstants.Alliance alliance() { return RobotConstants.Alliance.BLUE; }
}
