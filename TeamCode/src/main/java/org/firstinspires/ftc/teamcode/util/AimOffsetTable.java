package org.firstinspires.ftc.teamcode.util;

import org.firstinspires.ftc.teamcode.RobotConstants;

import java.util.ArrayList;
import java.util.List;

/**
 * Distance -> turret aim offset (degrees, + = left), MEASURED with T23. The same idea as
 * {@link ShotTable} for RPM: stand at a distance, nudge the aim until the balls go in, save.
 *
 * <p>Between points: a straight line. Past the ends: the end value (so one point is a constant
 * offset everywhere). Starts from {@link RobotConstants.Turret#AIM_OFFSET_TABLE}; points saved in
 * T23 are lost when the robot app restarts, so copy the printed line into RobotConstants.
 */
public final class AimOffsetTable {

    private AimOffsetTable() {}

    private static final double SAME_SPOT_IN = 6.0;

    /** Sorted by distance. [i][0] = inches, [i][1] = degrees. */
    private static final List<double[]> points = new ArrayList<>();

    static {
        for (double[] p : RobotConstants.Turret.AIM_OFFSET_TABLE) {
            if (p != null && p.length >= 2) add(p[0], p[1]);
        }
    }

    /** Offset in degrees at this camera-to-tags distance. 0 if the table is empty. */
    public static synchronized double degAt(double distanceIn) {
        int n = points.size();
        if (n == 0 || !(distanceIn > 0)) return n == 1 ? points.get(0)[1] : 0;
        double[] first = points.get(0), last = points.get(n - 1);
        if (distanceIn <= first[0]) return first[1];
        if (distanceIn >= last[0]) return last[1];
        for (int i = 0; i < n - 1; i++) {
            double[] a = points.get(i), b = points.get(i + 1);
            if (distanceIn <= b[0]) {
                double f = (distanceIn - a[0]) / (b[0] - a[0]);
                return a[1] + f * (b[1] - a[1]);
            }
        }
        return last[1];
    }

    public static double radAt(double distanceIn) { return Math.toRadians(degAt(distanceIn)); }

    /** Save "at this distance, this offset scores". Replaces a point within 6 in of it. */
    public static synchronized void add(double distanceIn, double deg) {
        if (!(distanceIn > 0)) return;
        for (int i = 0; i < points.size(); i++) {
            if (Math.abs(points.get(i)[0] - distanceIn) < SAME_SPOT_IN) { points.remove(i); break; }
        }
        int at = 0;
        while (at < points.size() && points.get(at)[0] < distanceIn) at++;
        points.add(at, new double[]{distanceIn, deg});
    }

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

    public static synchronized String describe() {
        if (points.isEmpty()) return "(empty -- no offset)";
        StringBuilder sb = new StringBuilder();
        for (double[] p : points) {
            if (sb.length() > 0) sb.append("  ");
            sb.append(String.format("%.0fin=%+.1f", p[0], p[1]));
        }
        return sb.toString();
    }

    /** The table as Java, ready to paste into RobotConstants.Turret.AIM_OFFSET_TABLE. */
    public static synchronized String asJava() {
        StringBuilder sb = new StringBuilder("{");
        for (double[] p : points) {
            if (sb.length() > 1) sb.append(", ");
            sb.append(String.format("{%.0f, %.1f}", p[0], p[1]));
        }
        return sb.append("}").toString();
    }
}
