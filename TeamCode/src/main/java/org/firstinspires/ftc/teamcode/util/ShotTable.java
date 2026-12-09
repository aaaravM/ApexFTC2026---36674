package org.firstinspires.ftc.teamcode.util;

import org.firstinspires.ftc.teamcode.RobotConstants;

import java.util.ArrayList;
import java.util.List;

/**
 * Distance -> flywheel RPM, MEASURED on the field instead of worked out from physics.
 *
 * <h2>Why a table</h2>
 * The physics in {@link Ballistics} needs the ball's "transfer efficiency", a number nobody can
 * measure directly, and a 0.05 error in it is a few hundred RPM. A table of shots that actually
 * went in has no unknowns: stand at a distance, change the RPM until it scores, save. Between saved
 * points the RPM is a straight line; past the ends it follows the physics curve, scaled to agree
 * with the nearest saved point. One point is already a big improvement; 4-5 points across the
 * field is the goal.
 *
 * <h2>Where the points come from</h2>
 * {@link RobotConstants.Shoot#RPM_TABLE} (committed, survives restarts) plus anything saved in T18
 * this session (lost when the robot app restarts -- photograph the screen and put the numbers in
 * RobotConstants).
 *
 * <h2>Moving shots</h2>
 * The distance used is the VIRTUAL distance from {@link Ballistics#solve}: driving toward the HIVE
 * makes it shorter (less RPM), driving away makes it longer (more RPM).
 */
public final class ShotTable {

    private ShotTable() {}

    /** Points closer than this are the same spot: saving again replaces the old one. */
    private static final double SAME_SPOT_IN = 6.0;

    /** Sorted by distance. [i][0] = inches, [i][1] = rpm. */
    private static final List<double[]> points = new ArrayList<>();

    /** Gunner trim, RPM, added to every shot. Not saved; 0 at every app start. */
    private static double trimRpm = 0;

    static {
        for (double[] p : RobotConstants.Shoot.RPM_TABLE) {
            if (p != null && p.length >= 2) add(p[0], p[1]);
        }
    }

    // ---------------------------------------------------------------------------------------------
    // Lookup
    // ---------------------------------------------------------------------------------------------

    /** True once at least one point exists; until then the physics alone sets the RPM. */
    public static synchronized boolean hasData() { return !points.isEmpty(); }

    /**
     * RPM for a shot of {@code distanceIn} (virtual, horizontal), INCLUDING the trim.
     *
     * @param physicsRpm the physics answer at this distance (NaN if it has none)
     * @param physicsAt  physics RPM at any distance, to extend past the ends of the table
     */
    public static synchronized double rpmAt(double distanceIn, double physicsRpm,
                                            java.util.function.DoubleUnaryOperator physicsAt) {
        return baseRpmAt(distanceIn, physicsRpm, physicsAt) + trimRpm;
    }

    private static double baseRpmAt(double d, double physicsRpm,
                                     java.util.function.DoubleUnaryOperator physicsAt) {
        int n = points.size();
        if (n == 0) return physicsRpm;

        double[] first = points.get(0), last = points.get(n - 1);
        if (d <= first[0]) return extend(first, d, physicsRpm, physicsAt);
        if (d >= last[0])  return extend(last, d, physicsRpm, physicsAt);

        for (int i = 0; i < n - 1; i++) {
            double[] a = points.get(i), b = points.get(i + 1);
            if (d <= b[0]) {
                double f = (d - a[0]) / (b[0] - a[0]);
                return a[1] + f * (b[1] - a[1]);
            }
        }
        return last[1];
    }

    /** Past the end of the table: follow the physics' shape, scaled to match the end point. */
    private static double extend(double[] end, double d, double physicsRpm,
                                 java.util.function.DoubleUnaryOperator physicsAt) {
        double physEnd = physicsAt.applyAsDouble(end[0]);
        if (Double.isNaN(physicsRpm) || Double.isNaN(physEnd) || physEnd <= 1) return end[1];
        return end[1] * physicsRpm / physEnd;
    }

    // ---------------------------------------------------------------------------------------------
    // Editing (T18)
    // ---------------------------------------------------------------------------------------------

    /** Save "at this distance, this RPM scores". Replaces a point within 6 in of it. */
    public static synchronized void add(double distanceIn, double rpm) {
        if (distanceIn <= 0 || rpm <= 0) return;
        for (int i = 0; i < points.size(); i++) {
            if (Math.abs(points.get(i)[0] - distanceIn) < SAME_SPOT_IN) { points.remove(i); break; }
        }
        int at = 0;
        while (at < points.size() && points.get(at)[0] < distanceIn) at++;
        points.add(at, new double[]{distanceIn, rpm});
    }

    /** Delete the point nearest this distance. Returns false if the table is empty. */
    public static synchronized boolean removeNearest(double distanceIn) {
        if (points.isEmpty()) return false;
        int best = 0;
        for (int i = 1; i < points.size(); i++) {
            if (Math.abs(points.get(i)[0] - distanceIn) < Math.abs(points.get(best)[0] - distanceIn)) best = i;
        }
        points.remove(best);
        return true;
    }

    public static synchronized int size() { return points.size(); }

    public static synchronized double getTrimRpm() { return trimRpm; }

    public static synchronized void setTrimRpm(double rpm) { trimRpm = rpm; }

    /** "45in=2150  62in=2300  80in=2450", or "(empty)". For the screen and for photos. */
    public static synchronized String describe() {
        if (points.isEmpty()) return "(empty -- using physics)";
        StringBuilder sb = new StringBuilder();
        for (double[] p : points) {
            if (sb.length() > 0) sb.append("  ");
            sb.append(String.format("%.0fin=%.0f", p[0], p[1]));
        }
        return sb.toString();
    }

    /** The table as Java source, ready to paste into RobotConstants.Shoot.RPM_TABLE. */
    public static synchronized String asJava() {
        StringBuilder sb = new StringBuilder("{");
        for (double[] p : points) {
            if (sb.length() > 1) sb.append(", ");
            sb.append(String.format("{%.0f, %.0f}", p[0], p[1]));
        }
        return sb.append("}").toString();
    }
}
