package org.firstinspires.ftc.teamcode.opmodes.autos;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.util.StartCheck;

/**
 * {@link TipAuto} for the BLUE alliance: every red pose <b>rotated 180 degrees about the field
 * centre</b>, (x, y, h) -> (144 - x, 144 - y, h + 180).
 *
 * <p>Rotation, not reflection, because the field is point-symmetric: EFSG 8.3 puts the red
 * LOADING ZONE on A5 and blue's on F2, EFSG 8.4 puts the red GARDEN on A1 and blue's on F6, and a
 * 180 degree rotation maps each onto the other exactly. So:
 * <ul>
 *   <li>START: back on the REAR wall, facing the audience, LEFT wheels on the D|E seam (x = 96) --
 *       the second tile seam counting from the BLUE wall, exactly as red counts from the red wall.</li>
 *   <li>GARDEN: along the rear wall of tile F6, ending against the blue wall.</li>
 *   <li>FLOWER: blue's audience-wall FLOWER on the D|E seam (x = 96), robot facing it.</li>
 *   <li>PARK: just inside blue's LOADING ZONE on tile F2.</li>
 * </ul>
 *
 * <p>A mirror is only as right as the red poses it copies. Drive it with DRY_RUN on the practice
 * field before a match.
 */
@Autonomous(name = "TIP AUTO (Blue)", group = "Match", preselectTeleOp = "APEX TeleOp 2.0 (match)")
public class TipAutoBlue extends TipAuto {

    private static Pose mirror(Pose red) {
        return POSES.of(StartCheck.blueX(red.x()), StartCheck.blueY(red.y()),
                StartCheck.blueHeadingDeg(Math.toDegrees(red.heading())));
    }

    @Override protected Pose startPose()     { return mirror(TipAutoRed.START); }
    @Override protected Pose parkPose()      { return mirror(TipAutoRed.PARK); }
    @Override protected Pose gardenEndPose() { return mirror(TipAutoRed.GARDEN_END); }
    @Override protected Pose gardenClearPose() { return mirror(TipAutoRed.GARDEN_CLEAR); }
    @Override protected Pose flowerPose()    { return mirror(TipAutoRed.FLOWER); }
    @Override protected Pose[] flowerRouteControls() {
        return new Pose[]{mirror(TipAutoRed.FLOWER_ROUTE_C1), mirror(TipAutoRed.FLOWER_ROUTE_C2)};
    }
    @Override protected Pose fallbackParkViaPose() { return mirror(TipAutoRed.FALLBACK_PARK_VIA); }

    /** A 180 degree rotation sends +y to -y, so the fallback clear strafes the other way. */
    @Override protected double clearOffsetYIn() { return -TipAutoRed.CLEAR_OFFSET_Y_IN; }

    @Override protected RobotConstants.Alliance alliance() { return RobotConstants.Alliance.BLUE; }
}
