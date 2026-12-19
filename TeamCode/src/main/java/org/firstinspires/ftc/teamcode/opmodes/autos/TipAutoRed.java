package org.firstinspires.ftc.teamcode.opmodes.autos;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.RobotConstants;

/**
 * {@link TipAuto} for the RED alliance. <b>This file is where the field coordinates live.</b>
 *
 * <p>Field frame: origin at the corner where the RED wall meets the AUDIENCE wall. +x runs along
 * the audience wall toward blue, +y runs from the audience wall to the rear wall. Heading 0 faces
 * +x (toward blue), 90 faces the rear wall, 180 faces the red wall. Tiles are 24 in, so the tile
 * seams sit at 24, 48, 72, 96, 120.
 *
 * <h2>The numbers you might have to change after the DRY RUN</h2>
 * <ul>
 *   <li>{@link #ROBOT_WIDTH_IN} / {@link #ROBOT_DEPTH_IN} -- measure the robot. 18 is the legal
 *       maximum, so it is the worst case.</li>
 *   <li>{@link #FLOWER_GAP_IN} -- the gap between the robot's FRONT and the FLOWER when it
 *       stops there. 12 in (the team, after the second run). If the arm falls short of the balls,
 *       make it smaller; if anything touches the FLOWER, make it bigger.</li>
 *   <li>{@link #GARDEN_BACKOFF_IN} -- how far the robot moves toward the middle, off both walls,
 *       after the GARDEN and before it turns for the FLOWER. 3 in.</li>
 *   <li>{@link #GARDEN_WALL_GAP_IN} -- how far the FRONT stops short of the red wall at the end
 *       of the GARDEN run. If it still touches the wall, make it bigger; if it leaves the last
 *       GARDEN ball by the wall, make it smaller.</li>
 *   <li>{@link #PARK} -- if the robot stops short of the LOADING ZONE tape, lower its x.</li>
 * </ul>
 */
@Autonomous(name = "TIP AUTO (Red)", group = "Match", preselectTeleOp = "APEX TeleOp 2.0 (match)")
public class TipAutoRed extends TipAuto {

    /** The tile seam the robot's two LEFT wheels line up on: the B|C seam, 48 in. */
    public static final double LEFT_WHEEL_SEAM_X = 2 * 24.0;

    /**
     * Robot footprint, inches. 18 in is R102's STARTING CONFIGURATION maximum, so it is the worst
     * case. If the robot is smaller, change these two and every pose below follows.
     */
    public static final double ROBOT_WIDTH_IN = 18.0;
    public static final double ROBOT_DEPTH_IN = 18.0;

    /**
     * Where the robot STARTS: <b>both left wheels on the B|C tile seam (the right edge of the
     * second tile from the red wall), back flush against the audience wall, facing into the
     * field.</b> No tape measure needed.
     *
     * <p>Legal under G304, and checked on the INIT screen every time: whole robot in column C
     * (6 in to spare before the x = 72 divide), touching the perimeter wall, nowhere near tile A5
     * (the LOADING ZONE), not touching a FLOWER.
     */
    public static final Pose START = POSES.of(
            LEFT_WHEEL_SEAM_X + ROBOT_WIDTH_IN / 2.0,   // left wheels on the seam, robot to its right
            ROBOT_DEPTH_IN / 2.0,                        // back flush against the audience wall
            90);                                         // facing into the field

    /**
     * How far the robot's FRONT stops short of the red wall at the end of the GARDEN run, inches.
     *
     * <p>Was 0, the front exactly on the wall. In the first dry run (2026-12-18) the robot went a
     * little too far, hit the wall and kept pushing: with a target ON the wall, any overshoot or
     * odometry error puts the target behind the wall and the hold keeps driving at it.
     */
    public static final double GARDEN_WALL_GAP_IN = 2.0;

    /**
     * End of the GARDEN sweep: front {@link #GARDEN_WALL_GAP_IN} short of the red wall, left side
     * along the audience wall.
     *
     * <p>The red GARDEN is the strip along the bottom edge of tile A1 (x = 0..23 against the
     * audience wall). The robot runs along that wall with the intake on until its front is
     * GARDEN_WALL_GAP_IN from the red wall.
     */
    public static final Pose GARDEN_END = POSES.of(
            GARDEN_WALL_GAP_IN + ROBOT_DEPTH_IN / 2.0, ROBOT_WIDTH_IN / 2.0, 180);

    /**
     * After the GARDEN, the robot moves this far toward the middle of the field, off BOTH walls,
     * before it turns and drives to the FLOWER, inches.
     *
     * <p>Team, second run 2026-12-18: "we need some more clearance from the wall, so we intake the
     * garden, and then we go to the middle like 3 inches". At GARDEN_END the left side is on the
     * audience wall and the front is 2 in from the red wall, so the turn toward the FLOWER started
     * with no room for a corner to swing (0.3 in in the closed-loop sim).
     */
    public static final double GARDEN_BACKOFF_IN = 3.0;

    /**
     * Where the FLOWER drive starts: GARDEN_END moved {@link #GARDEN_BACKOFF_IN} away from the red
     * wall and {@link #GARDEN_BACKOFF_IN} off the audience wall, still facing the red wall. Front
     * 5 in from the red wall, left side 3 in from the audience wall.
     */
    public static final Pose GARDEN_CLEAR = POSES.of(
            GARDEN_WALL_GAP_IN + GARDEN_BACKOFF_IN + ROBOT_DEPTH_IN / 2.0,
            GARDEN_BACKOFF_IN + ROBOT_WIDTH_IN / 2.0, 180);

    /** How far the FLOWER sticks out from the wall: a tube about 4.3 in across (Manual 9.7, Fig 9-12). */
    public static final double FLOWER_DEPTH_IN = 4.3;

    /**
     * Gap between the robot's FRONT and the FLOWER where the robot stops, inches.
     *
     * <p>12 in. Team, second run 2026-12-18: "we need another 6 inches for the flower", on top of
     * the 6 in it had (the flower intake arm comes out 6 in from the front). Was 0.7 in before that:
     * in the first dry run the robot drove into the FLOWER, kept pushing, and dented the wall.
     */
    public static final double FLOWER_GAP_IN = 12.0;

    /**
     * At the rear-wall FLOWER on the B|C seam (x = 48), <b>facing it</b> (heading 90), front
     * {@link #FLOWER_GAP_IN} from it. Volley 2, the flower pickup and volley 3 all happen here
     * without the robot moving. From here the HIVE is at about -153 deg in the turret frame (right
     * shoulder), inside the -250 deg limit, about 52 in away.
     */
    public static final Pose FLOWER = POSES.of(
            LEFT_WHEEL_SEAM_X, 144.0 - FLOWER_DEPTH_IN - FLOWER_GAP_IN - ROBOT_DEPTH_IN / 2.0, 90);

    /**
     * Control points of the curved drive from GARDEN_CLEAR up to FLOWER (with
     * {@link TipAuto#FLOWER_TURN_DONE_AT}: the turn is done halfway).
     *
     * <p>The straight line cut the corner of the HIVE frame. The frame is 49.46 in wide and
     * 38.95 in deep at its base, centred on the field (Manual 9.6.1, Fig 9-8), so its red-side foot
     * runs along x = 47.3 from y = 52.5 to 91.5, and the robot's back corner, swung out by the
     * turn, crossed it by about 2.5 in (review + closed-loop sim, 2026-12-18). The corridor beside
     * it is pinched by the red-wall FLOWER, which sticks 4.3 in out of the red wall at y = 46-50.
     * This curve was searched for the most room from both: about 9.4 in from each and 3.4 in from
     * every wall, every inch of the way, with the robot always getting closer to the FLOWER (the
     * stuck test needs that). It reaches the FLOWER spot moving sideways along the wall, not into
     * it. 121 in long. (Re-searched 2026-12-18 for GARDEN_CLEAR and the 12 in FLOWER gap.)
     *
     * <p>If GARDEN_CLEAR or FLOWER move, re-check this curve against the frame.
     */
    public static final Pose FLOWER_ROUTE_C1 = POSES.of(42.0, 36.0, 90);
    public static final Pose FLOWER_ROUTE_C2 = POSES.of(9.0, 121.0, 90);

    /**
     * Fallback only (no time, or the HIVE never seen): pass here on the way from the clear spot
     * to PARK. The straight slide from (57, 31) to PARK went through the red end of the HIVE
     * frame, about 9 in deep (review, 2026-12-18); via here the robot stays 10 in clear of it.
     */
    public static final Pose FALLBACK_PARK_VIA = POSES.of(28.0, 34.0, 90);

    /**
     * Where the robot PARKS: just inside the red LOADING ZONE.
     *
     * <p>PARK scores for being "at least partially in its ALLIANCE'S LOADING ZONE" (Manual 10.5.4,
     * TU14). The red zone is on tile A5 along the red wall, x = 0..11, y = 96..120. Centred here an
     * 18 in robot covers x = 8..26, y = 109..127, so 3 in of it is over the zone: "just touching",
     * with enough overlap to survive an inch or two of odometry error. Same heading as at the
     * FLOWER, so the park is a straight slide with no turn.
     */
    public static final Pose PARK = POSES.of(17.0, 118.0, 90);

    /**
     * Fallback only (no time, or no HIVE sighting): strafe this far along +y from START to clear
     * the HIVE for LEAVE before parking.
     */
    public static final double CLEAR_OFFSET_Y_IN = 22.0;

    @Override protected Pose startPose()     { return START; }
    @Override protected Pose parkPose()      { return PARK; }
    @Override protected Pose gardenEndPose() { return GARDEN_END; }
    @Override protected Pose gardenClearPose() { return GARDEN_CLEAR; }
    @Override protected Pose flowerPose()    { return FLOWER; }
    @Override protected Pose[] flowerRouteControls() {
        return new Pose[]{FLOWER_ROUTE_C1, FLOWER_ROUTE_C2};
    }
    @Override protected Pose fallbackParkViaPose() { return FALLBACK_PARK_VIA; }
    @Override protected double clearOffsetYIn() { return CLEAR_OFFSET_Y_IN; }
    @Override protected RobotConstants.Alliance alliance() { return RobotConstants.Alliance.RED; }
}
