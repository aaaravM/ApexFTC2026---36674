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

    /**
     * Saved shots. [i] = {distance in, yaw deg, rpm}, sorted by distance within a yaw band.
     *
     * <p>YAW is how far round the HIVE's face the robot was standing, 0 = square on to the metal
     * frame. It is a separate axis from distance because the CELL is a tilted slot, not a hole:
     * the same flight that drops in at 0 deg arrives across the opening at 40 deg.
     */
    private static final List<double[]> points = new ArrayList<>();

    /** Saved shots are grouped into bands this wide, matching the team's 10-degree sweep. */
    public static final double YAW_BAND_DEG = 10.0;

    /**
     * Yaw of the shot being solved right now, set each loop by AimController.
     *
     * <p>A static, like trimRpm, because Ballistics.solve is static and threading a yaw through
     * every caller would touch half the repo. Unlike trimRpm it is REFRESHED EVERY LOOP rather
     * than remembered, so it cannot go stale between OpModes.
     */
    private static double currentYawDeg = 0;

    public static synchronized void setCurrentYawDeg(double y) { currentYawDeg = y; }

    public static synchronized double getCurrentYawDeg() { return currentYawDeg; }

    private static double band(double yawDeg) {
        return Math.round(yawDeg / YAW_BAND_DEG) * YAW_BAND_DEG;
    }

    /** Gunner trim, RPM, added to every shot. Not saved; 0 at every app start. */
    private static double trimRpm = 0;

    static {
        // Accepts both shapes: {distance, rpm} from before yaw existed (treated as 0 deg, square
        // on), and {distance, yaw, rpm} from the angle sweep.
        for (double[] p : RobotConstants.Shoot.RPM_TABLE) {
            if (p == null) continue;
            if (p.length >= 3)      add(p[0], p[1], p[2]);
            else if (p.length == 2) add(p[0], 0.0, p[1]);
        }
    }

    // ---------------------------------------------------------------------------------------------
    // Lookup
    // ---------------------------------------------------------------------------------------------

    /** True once at least one point exists; until then the physics alone sets the RPM. */
    public static synchronized boolean hasData() { return !points.isEmpty(); }

    /**
     * RPM for a shot of {@code distanceIn} (camera-to-tags inches), INCLUDING the trim.
     *
     * <h3>How the RPM is decided (2026-12-11)</h3>
     * <ul>
     *   <li>No saved points: pure physics.</li>
     *   <li>At and between saved points: straight line between them (what actually scored).</li>
     *   <li>Past the ends: the ballistic curve, with its LAUNCH ANGLE FITTED to all the saved
     *       points, scaled through the nearest end point. The real shots behave nothing like the
     *       hood's 78 deg (66 in = 2317, 74 in = 2335: almost flat), so the old unfitted curve
     *       added ~170 rpm every 8 in past the table. One point: {@code Shoot.RPM_MODEL_PITCH_DEG}.</li>
     * </ul>
     *
     * @param physicsRpm physics answer here (used only when the table is empty)
     * @param dz         tags height above the camera lens, inches
     * @param rise       tags height above the muzzle, inches
     */
    public static synchronized double rpmAt(double distanceIn, double physicsRpm,
                                            double dz, double rise, BallType ball) {
        return rpmAt(distanceIn, currentYawDeg, physicsRpm, dz, rise, ball);
    }

    /**
     * RPM for a shot of {@code distanceIn} taken from {@code yawDeg} round the HIVE face.
     *
     * <h3>How the two axes combine</h3>
     * Saved shots are grouped into {@link #YAW_BAND_DEG} bands. Within a band the distance maths
     * is EXACTLY what it has always been -- straight line between saved points, physics curve
     * past the ends -- so a table with one band behaves identically to before yaw existed. Across
     * bands the answer is a straight line between the two that bracket the shot, and clamped to
     * the nearest band outside the range that has data.
     *
     * <p>Blending bands rather than fitting a surface is deliberate: with a handful of points a
     * fitted surface can do anything between them, and this robot has already lost a day to a
     * curve fit inventing a shape its data never showed it.
     */
    public static synchronized double rpmAt(double distanceIn, double yawDeg, double physicsRpm,
                                            double dz, double rise, BallType ball) {
        List<Double> bands = bandsWithData();
        if (bands.isEmpty()) return physicsRpm + trimRpm;
        if (bands.size() == 1) {
            return inBand(bands.get(0), distanceIn, physicsRpm, dz, rise, ball) + trimRpm;
        }
        double y = yawDeg;
        if (y <= bands.get(0)) {
            return inBand(bands.get(0), distanceIn, physicsRpm, dz, rise, ball) + trimRpm;
        }
        if (y >= bands.get(bands.size() - 1)) {
            return inBand(bands.get(bands.size() - 1), distanceIn, physicsRpm, dz, rise, ball) + trimRpm;
        }
        for (int i = 0; i < bands.size() - 1; i++) {
            double lo = bands.get(i), hi = bands.get(i + 1);
            if (y <= hi) {
                double f = (y - lo) / (hi - lo);
                double a = inBand(lo, distanceIn, physicsRpm, dz, rise, ball);
                double b = inBand(hi, distanceIn, physicsRpm, dz, rise, ball);
                return a + f * (b - a) + trimRpm;
            }
        }
        return inBand(bands.get(bands.size() - 1), distanceIn, physicsRpm, dz, rise, ball) + trimRpm;
    }

    /** Distinct yaw bands that have at least one saved shot, ascending. */
    private static List<Double> bandsWithData() {
        List<Double> out = new ArrayList<>();
        for (double[] p : points) {
            double b = band(p[1]);
            if (!out.contains(b)) out.add(b);
        }
        java.util.Collections.sort(out);
        return out;
    }

    /** The old distance-only lookup, restricted to the shots saved in one yaw band. */
    private static double inBand(double bandDeg, double d, double physicsRpm,
                                 double dz, double rise, BallType ball) {
        List<double[]> in = new ArrayList<>();
        for (double[] p : points) {
            if (Math.abs(band(p[1]) - bandDeg) < 1e-9) in.add(p);
        }
        return baseRpmAt(in, d, physicsRpm, dz, rise, ball);
    }

    private static double baseRpmAt(List<double[]> points, double d, double physicsRpm,
                                    double dz, double rise, BallType ball) {
        int n = points.size();
        if (n == 0) return physicsRpm;

        double[] first = points.get(0), last = points.get(n - 1);
        if (d >= first[0] && d <= last[0]) {
            for (int i = 0; i < n - 1; i++) {
                double[] a = points.get(i), b = points.get(i + 1);
                if (d <= b[0]) {
                    double f = (d - a[0]) / (b[0] - a[0]);
                    return a[2] + f * (b[2] - a[2]);
                }
            }
            return last[2];
        }
        double[] end = d < first[0] ? first : last;
        // BELOW the table, use the REAL hood angle; above it, the fit.
        //
        // Without this, every shot closer than the table's first point commands a FLAT 2317 rpm.
        // With two saved points 8 in apart whose rpm rises 0.78%, fittedPitchDeg must put the
        // bottom of the fixed-angle curve between them -- it returns ~39 deg, not the real 62 deg
        // hood. A minimum at ~67 in means the model wants MORE rpm at every closer distance, so
        // the Math.min below pins the answer to the 66 in value. Same rpm + fixed hood = the same
        // trajectory, so the ball flew 61.5 in of floor distance wherever the robot stood: ~18 in
        // long at 44 in, ~46 in long at 32 in, against a 5.6 in vertical acceptance.
        double pitch = d < first[0]
                ? RobotConstants.Shoot.LAUNCH_PITCH_DEG
                : fittedPitchDeg(dz, rise, ball);
        double mEnd = model(end[0], dz, rise, ball, pitch);
        double mHere = model(d, dz, rise, ball, pitch);
        if (Double.isNaN(mEnd) || Double.isNaN(mHere) || mEnd <= 1) return end[2];
        double r = end[2] * mHere / mEnd;
        // SAFETY: a fit from points close together cannot know the far-away shape. A fixed-angle
        // curve turns UP again very close in, and a fit can put that turn anywhere (2 points 8 in
        // apart put it at 66 in: "50 in needs 3760"). So: closer than the table never needs MORE
        // than its closest point, farther never LESS than its farthest. Save points there to know.
        return d < first[0] ? Math.min(r, end[2]) : Math.max(r, end[2]);
    }

    /** Ballistic RPM shape at camera-to-tags distance k for a launch angle. NaN if unreachable. */
    public static double model(double k, double dz, double rise, BallType ball, double pitchDeg) {
        if (k <= Math.abs(dz)) return Double.NaN;
        return Ballistics.stationaryRpm(Math.sqrt(k * k - dz * dz), rise, ball, pitchDeg);
    }

    // ---- Launch-angle fit, cached ----
    private static double cacheDz = Double.NaN, cacheRise = Double.NaN, cachePitch = Double.NaN;
    private static int cacheVersion = -1, version = 0;

    /**
     * The launch angle that makes the ballistic curve go through the saved points best (least
     * squares on log RPM, with a free overall scale -- the scale is the transfer efficiency, which
     * nobody knows either). Fewer than 2 points: {@code Shoot.RPM_MODEL_PITCH_DEG}.
     */
    public static synchronized double fittedPitchDeg(double dz, double rise, BallType ball) {
        if (points.size() < 2) return RobotConstants.Shoot.RPM_MODEL_PITCH_DEG;
        if (cacheVersion == version && Math.abs(dz - cacheDz) < 1 && Math.abs(rise - cacheRise) < 1) {
            return cachePitch;
        }
        double best = RobotConstants.Shoot.RPM_MODEL_PITCH_DEG, bestErr = Double.MAX_VALUE;
        for (double p = 30; p <= 85.001; p += 0.25) {
            double sum = 0, sum2 = 0;
            int m = 0;
            boolean ok = true;
            for (double[] pt : points) {
                double r = model(pt[0], dz, rise, ball, p);
                if (Double.isNaN(r) || r <= 1) { ok = false; break; }
                double e = Math.log(pt[2] / r);
                sum += e; sum2 += e * e; m++;
            }
            if (!ok || m == 0) continue;
            double err = sum2 - sum * sum / m;   // spread after removing the best scale
            if (err < bestErr - 1e-12) { bestErr = err; best = p; }
        }
        cacheDz = dz; cacheRise = rise; cachePitch = best; cacheVersion = version;
        return best;
    }

    /** For the screen: the fitted launch angle with the last geometry seen. */
    public static synchronized double lastFittedPitchDeg() {
        return Double.isNaN(cachePitch) || points.size() < 2
                ? RobotConstants.Shoot.RPM_MODEL_PITCH_DEG : cachePitch;
    }
    // ---------------------------------------------------------------------------------------------
    // Editing (T18)
    // ---------------------------------------------------------------------------------------------

    /** Save "at this distance, this RPM scores". Replaces a point within 6 in of it. */
    public static synchronized void add(double distanceIn, double rpm) {
        add(distanceIn, currentYawDeg, rpm);
    }

    /**
     * Save "standing this far away and this far round the HIVE face, this RPM scores".
     *
     * <p>Replaces a shot within {@link #SAME_SPOT_IN} inches IN THE SAME YAW BAND, so re-shooting
     * 60 in at +30 deg overwrites the old 60 in at +30 deg but leaves 60 in at 0 deg alone.
     */
    public static synchronized void add(double distanceIn, double yawDeg, double rpm) {
        if (distanceIn <= 0 || rpm <= 0) return;
        double b = band(yawDeg);
        for (int i = 0; i < points.size(); i++) {
            double[] q = points.get(i);
            if (Math.abs(band(q[1]) - b) < 1e-9 && Math.abs(q[0] - distanceIn) < SAME_SPOT_IN) {
                points.remove(i); break;
            }
        }
        int at = 0;
        while (at < points.size() && points.get(at)[0] < distanceIn) at++;
        points.add(at, new double[]{distanceIn, b, rpm});
        version++;
    }

    /** Delete the point nearest this distance. Returns false if the table is empty. */
    public static synchronized boolean removeNearest(double distanceIn) {
        if (points.isEmpty()) return false;
        // Nearest in (distance, yaw) together, so deleting a bad 30-degree shot cannot silently
        // remove the 0-degree one at the same distance. 1 degree counts as 0.5 inch.
        double b = band(currentYawDeg);
        int best = -1; double bestD = Double.MAX_VALUE;
        for (int i = 0; i < points.size(); i++) {
            double[] q = points.get(i);
            double dd = Math.abs(q[0] - distanceIn) + 0.5 * Math.abs(band(q[1]) - b);
            if (dd < bestD) { bestD = dd; best = i; }
        }
        if (best < 0) return false;
        points.remove(best);
        version++;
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
            sb.append(String.format("%.0fin@%+.0f=%.0f", p[0], p[1], p[2]));
        }
        return sb.toString();
    }

    /** The table as Java source, ready to paste into RobotConstants.Shoot.RPM_TABLE. */
    public static synchronized String asJava() {
        StringBuilder sb = new StringBuilder("{");
        for (double[] p : points) {
            if (sb.length() > 1) sb.append(", ");
            sb.append(String.format("{%.0f, %.0f, %.0f}", p[0], p[1], p[2]));
        }
        return sb.append("}").toString();
    }
}
