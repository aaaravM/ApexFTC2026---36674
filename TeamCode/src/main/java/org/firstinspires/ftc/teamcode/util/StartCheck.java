package org.firstinspires.ftc.teamcode.util;

import org.firstinspires.ftc.teamcode.RobotConstants;

/**
 * Checks a planned AUTO start pose against <b>G304</b> and says what is wrong with it, on the INIT
 * screen, before anybody presses PLAY.
 *
 * <h2>Why this exists</h2>
 * {@code TipAutoRed.START} was <b>(9.4147, 107.2321, 0)</b> for weeks, described in its own javadoc
 * as "MEASURED: red parking zone, robot flat against the left wall". Two of those three things are
 * false and the third is the problem:
 *
 * <ul>
 *   <li>"Parking zone" is not a BIOBUZZ term. The only zone you park in is the <b>LOADING ZONE</b>.</li>
 *   <li>The red LOADING ZONE is <b>tile A5</b> (Event Field Setup Guide 8.3: "[1] Red (on tile A5)")
 *       and it is <b>11 in deep from the wall</b> (Field Acceptance Checklist Rev 26-27.3, 3.4).
 *       A robot centre at x = 9.41, y = 107.2 is inside it.</li>
 *   <li><b>G304.E forbids starting in the LOADING ZONE.</b> So that pose does not lose points, it
 *       voids the start: "the MATCH will not start until remedied".</li>
 * </ul>
 *
 * <p>It was almost certainly copied from {@code BasicCompAuto.park = (9.4118, 107.414, 0)} -- the
 * same point to 0.2 in. Somebody used the AUTO <i>park</i> spot as the <i>start</i> spot, and
 * nothing in the code could notice. Now something can.
 *
 * <h2>What it checks, and what it cannot</h2>
 * Three of G304's eight conditions are geometric, so they can be checked from a pose:
 * <ul>
 *   <li><b>A</b> -- fully on your own alliance's side: red is FIELD columns A, B, C ({@code x < 72}),
 *       blue is D, E, F ({@code x > 72}). <b>The divide is x, not y</b> (G304.A, G402 blue box).</li>
 *   <li><b>C</b> -- <b>touching the perimeter wall.</b> Note this is the opposite of the driving
 *       rule: an 18 in robot's centre must be AT about 9 in at t = 0, not at least 9 in. A pose with
 *       half an inch of standoff is a pose the referee pushes flush, after which the odometry seed
 *       is wrong by that much.</li>
 *   <li><b>E</b> -- not in the LOADING ZONE.</li>
 * </ul>
 *
 * The other five (not entangled, not touching a FLOWER, STARTING CONFIGURATION, contacting exactly
 * 4 POLLEN, motionless) are physical and no amount of code can see them. The screen says so rather
 * than implying a green line means legal.
 *
 * <p>Every dimension here is the published nominal, and the manual stamps its own illustrations at
 * <b>+/- 1 in</b> (9.1), so {@link #MARGIN_IN} keeps the check from crying wolf. It is a sanity
 * check against a pose nobody measured -- not a referee.
 */
public final class StartCheck {

    private StartCheck() {}

    /** Field span, inches. "approximately 144 in. by 144 in." -- Competition Manual 9.2. */
    public static final double FIELD_IN = 144.0;

    /** Half the field: the red/blue divide runs along X here, between columns C and D. */
    public static final double DIVIDE_X_IN = FIELD_IN / 2;

    /**
     * Half the robot, inches. R102 sets an 18 in STARTING CONFIGURATION as a maximum, so this is
     * the worst case; a smaller robot has more room than this check gives it credit for.
     */
    public static final double HALF_ROBOT_IN = 9.0;

    /** LOADING ZONE depth from the wall, in. Field Acceptance Checklist Rev 26-27.3 item 3.4. */
    public static final double LOADING_ZONE_DEPTH_IN = 11.0;

    /** A tile. "approximately 24 in. by 24 in." -- Competition Manual 9.2. */
    public static final double TILE_IN = 24.0;

    /** Slack, because every published dimension carries +/- 1 in (Competition Manual 9.1). */
    public static final double MARGIN_IN = 1.0;

    /**
     * What is wrong with this start pose, or null if nothing geometric is.
     *
     * <p>Frame: origin at the inside corner where the RED wall meets the AUDIENCE wall (the outer
     * corner of tile A1), +x along the audience wall toward blue, +y away from the audience. That is
     * the frame this repo's poses are in -- inferred from {@code BasicCompAuto} agreeing with the
     * published tiles in five places (A1 = red GARDEN, A5 = red LOADING ZONE, and so on), <b>not</b>
     * from anything FIRST publishes. FIRST publishes no coordinate frame for BIOBUZZ.
     *
     * @param x       robot centre, field inches
     * @param y       robot centre, field inches
     * @param alliance which side it must stay on
     */
    public static String violation(double x, double y, RobotConstants.Alliance alliance) {
        boolean blue = alliance == RobotConstants.Alliance.BLUE;

        // ---- G304.A: fully contained on your own alliance's side. The divide is X. -----------
        if (blue) {
            if (x - HALF_ROBOT_IN < DIVIDE_X_IN - MARGIN_IN) {
                return String.format(
                        "G304.A -- BLUE must be fully in columns D-F (x > %.0f). Centre x=%.1f puts "
                                + "the robot %.1f in onto RED's half.",
                        DIVIDE_X_IN, x, DIVIDE_X_IN - (x - HALF_ROBOT_IN));
            }
        } else {
            if (x + HALF_ROBOT_IN > DIVIDE_X_IN + MARGIN_IN) {
                return String.format(
                        "G304.A -- RED must be fully in columns A-C (x < %.0f). Centre x=%.1f puts "
                                + "the robot %.1f in onto BLUE's half.",
                        DIVIDE_X_IN, x, (x + HALF_ROBOT_IN) - DIVIDE_X_IN);
            }
        }

        // ---- G304.E: not in the LOADING ZONE. ------------------------------------------------
        // Red is tile A5, blue is tile F2 (EFSG 8.3). Tiles are 24 in; A5 spans y = 96..120 against
        // the x = 0 wall, and F2 is its 180-degree partner against x = 144, y = 24..48. The zone is
        // 11 in deep from the wall (FAC 3.4).
        if (inLoadingZone(x, y, blue)) {
            return String.format(
                    "G304.E -- that is the %s LOADING ZONE (tile %s, %.0f in deep from the wall). "
                            + "You may PARK there, you may not START there. The MATCH will not "
                            + "start until it is moved.",
                    blue ? "BLUE" : "RED", blue ? "F2" : "A5", LOADING_ZONE_DEPTH_IN);
        }

        // ---- G304.C: TOUCHING the perimeter wall. ---------------------------------------------
        double nearest = Math.min(Math.min(x, y), Math.min(FIELD_IN - x, FIELD_IN - y));
        if (nearest > HALF_ROBOT_IN + MARGIN_IN) {
            return String.format(
                    "G304.C -- the robot must be TOUCHING the perimeter wall at the start. The "
                            + "nearest wall is %.1f in from the centre, so an 18 in robot is about "
                            + "%.1f in clear of it.",
                    nearest, nearest - HALF_ROBOT_IN);
        }

        return null;
    }

    private static boolean inLoadingZone(double x, double y, boolean blue) {
        double depth = LOADING_ZONE_DEPTH_IN + MARGIN_IN;
        if (blue) {
            // Tile F2, against the x = 144 wall.
            return x > FIELD_IN - depth && y > TILE_IN && y < 2 * TILE_IN;
        }
        // Tile A5, against the x = 0 wall.
        return x < depth && y > 4 * TILE_IN && y < 5 * TILE_IN;
    }

    /**
     * One line for the INIT screen: the violation, or a pass that is honest about its own limits.
     */
    public static String statusText(double x, double y, RobotConstants.Alliance alliance) {
        String bad = violation(x, y, alliance);
        if (bad != null) return "*** ILLEGAL START: " + bad;
        return "geometry OK -- still check by eye: touching the wall, clear of the FLOWER, "
                + "4 POLLEN touching, inside 18 in (G304.B/D/F/G/H)";
    }

    /**
     * The red to blue map: a <b>180 degree rotation about the field centre</b>.
     *
     * <p>Not a reflection, and getting this wrong is not subtle. Proof, from two official documents
     * rather than from the usual FTC convention:
     * <ul>
     *   <li>EFSG 8.3 -- red LOADING ZONE on tile <b>A5</b>, blue on <b>F2</b>. A 180 degree rotation
     *       maps A5 to F2 exactly. Reflecting about x = 72 gives F5; about y = 72 gives A2. Both
     *       are the wrong tile.</li>
     *   <li>EFSG 8.4 -- red GARDEN on tile <b>A1</b>, blue on <b>F6</b>. Rotation maps A1 to F6.
     *       Reflections give F1 or A6. Both wrong again.</li>
     * </ul>
     *
     * <p>So the field has <b>no</b> mirror symmetry about either midline, and a reflected blue pose
     * lands on the wrong wall. A reflection about y = 72 in particular keeps a "blue" robot in
     * column A, which is RED's half -- an illegal start under G304.A, aiming at the wrong HIVE.
     */
    public static double blueX(double redX) { return FIELD_IN - redX; }

    public static double blueY(double redY) { return FIELD_IN - redY; }

    public static double blueHeadingDeg(double redHeadingDeg) {
        double h = (redHeadingDeg + 180.0) % 360.0;
        if (h > 180.0) h -= 360.0;
        return h;
    }
}
