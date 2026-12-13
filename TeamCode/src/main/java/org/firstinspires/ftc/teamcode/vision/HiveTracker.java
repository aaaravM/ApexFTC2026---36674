package org.firstinspires.ftc.teamcode.vision;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.Odometry;
import org.firstinspires.ftc.teamcode.util.Ballistics;
import org.firstinspires.ftc.teamcode.subsystems.PoseSource;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;
import java.util.concurrent.TimeUnit;

/**
 * Tracks the HIVE CELL we want to shoot into, and keeps a field-frame estimate of where it is.
 *
 * <h2>Read this before designing around it: the BIOBUZZ target MOVES</h2>
 * The SDK 12.0 release notes are blunt about it -- <i>"since BIOBUZZ AprilTags move, they are not
 * suitable for absolute Field Localization."</i> The HIVE is bi-stable and TIPS when enough POLLEN
 * or NECTAR lands in the upward-facing CELL, which physically relocates the tags.
 *
 * <p>That inverts the usual FTC architecture, and it is worth being explicit about because the
 * obvious plan is the wrong one:
 * <ul>
 *   <li><b>Do not</b> use the tags to work out where the robot is, then compute the angle to a
 *       hard-coded goal coordinate. The goal coordinate does not exist -- the goal moves.</li>
 *   <li><b>Do</b> use the tags to measure where the target is right now, relative to us, and use
 *       odometry for the robot's own motion. Vision answers "where is the CELL", odometry answers
 *       "how fast am I going and which way am I facing".</li>
 * </ul>
 * One nice consequence: FIRST placed each cluster's origin at the <b>centre of the CELL opening</b>,
 * specifically so it can be aimed at directly. The pose you get back is already the aim point.
 *
 * <h2>What odometry adds on top of vision</h2>
 * Two things vision cannot do by itself:
 * <ol>
 *   <li><b>Bridging dropouts.</b> Each sighting is converted into a FIELD coordinate using the pose
 *       at that instant, then stored. When the camera loses the tags -- the turret slews, a robot
 *       drives through the view, the tag leaves the frame -- we keep converting that stored field
 *       coordinate back into a fresh robot-relative aim using current odometry. The turret keeps
 *       tracking through gaps of a second or more instead of giving up.</li>
 *   <li><b>Latency correction.</b> A webcam frame is 30-100 ms old by the time we process it. At
 *       60 in/s that is up to 6 inches of stale position. We pair the frame with the pose from
 *       {@code frameAcquisitionNanoTime}, not the pose now. See {@link Odometry#getPoseAt(long)}.</li>
 * </ol>
 */
public class HiveTracker {

    private final AprilTagProcessor aprilTag;
    private final VisionPortal visionPortal;

    // Filtered field-frame estimate of the aim point.
    private double targetFieldX, targetFieldY, targetFieldZ;
    private boolean hasEstimate;
    private long lastSightingNano;

    /** Frame-dedup state. See the guard in {@link #update}. */
    private long lastFrameNano = -1;
    private boolean sightingIsNew;
    private long sightingCount;

    /** The cluster we are aiming at; others are ignored while it stays in view. */
    private String lockedClusterName;
    /** How long the locked cluster may be hidden before we accept a different one. */
    private static final double CLUSTER_SWITCH_SEC = 1.0;

    // Most recent raw sighting, for telemetry.
    // ---- Motion-gated memory of a FIXED target. See RobotConstants.Hive. ----
    public enum TargetState {
        /** Nothing has ever been seen, or the memory has gone past use. */
        NONE,
        /** The camera has it right now. */
        LIVE,
        /** Not in view, but odometry says the remembered position is still good enough to SHOOT. */
        MEMORY,
        /** Still worth pointing at, but too drifted to fire on. Drive closer or re-acquire. */
        MEMORY_STALE
    }

    private long latchNano;
    private double pathSinceLatchIn, netTurnSinceLatchRad;
    private double lastOdoX, lastOdoY, lastOdoHeading;
    private boolean odoPrimed;
    private double rangeToLatchIn;
    private int sightingsSinceLatch;

    private double lastRange, lastBearingDeg, lastElevationDeg;
    private int lastPercentFound;
    private String lastClusterName = "none";
    private int detectionCount;

    public HiveTracker(HardwareMap hardwareMap) {
        // The default tag library is already getCurrentGameTagLibrary(), which in SDK 12.0 returns
        // the BIOBUZZ tags and their cluster definitions. We do not need to supply it.
        // THE INTRINSICS ARE NOT OPTIONAL, and leaving them out is a silent 26% range error.
        //
        // Without setLensIntrinsics the SDK falls back to a hardcoded default of
        // fx = fy = 578.272, cx = 402.145, cy = 221.506 -- Logitech C920 values at 800x448. Our
        // camera is an Arducam OV9281 whose fx at 640 wide is about 457. The tag solver recovers
        // range from the tag's apparent size as range = fx * tagSize / pixelSize, so a focal
        // length 578/457 = 1.265x too large reports every HIVE as 26.5% further away than it is.
        //
        // That error does not announce itself. The tag is still detected, the axes still draw on
        // the preview, the bearing is still roughly right -- only the range is wrong, and it flows
        // straight into HiveTracker's field estimate and from there into every ballistic solution.
        // It would read as "the shooter is miscalibrated" for the rest of the season.
        aprilTag = new AprilTagProcessor.Builder()
                .setDrawAxes(true)
                .setDrawTagOutline(true)
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .setLensIntrinsics(
                        RobotConstants.Camera.fxAt(RobotConstants.Camera.WIDTH),
                        RobotConstants.Camera.fyAt(RobotConstants.Camera.WIDTH),
                        RobotConstants.Camera.cxAt(RobotConstants.Camera.WIDTH),
                        RobotConstants.Camera.cyAt(RobotConstants.Camera.HEIGHT))
                .build();

        // Decimation 3 at 1280x720 (the only small-enough mode the camera offers) -- the same
        // setting the team's working TurretAutoAim used. It searches a ~427x240 image, so it is
        // about as fast as the old 640x400 at 2. Lower to 2 if far tags drop out.
        aprilTag.setDecimation(3);

        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, RobotConstants.Names.WEBCAM))
                .setCameraResolution(new Size(RobotConstants.Camera.WIDTH, RobotConstants.Camera.HEIGHT))
                .addProcessor(aprilTag)
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .enableLiveView(true)
                .build();
    }

    /**
     * Lock the exposure short and crank the gain.
     *
     * <p>This is not optional on a robot that shoots while driving. On auto-exposure the camera
     * lengthens the exposure in typical gym lighting, and a moving robot then smears the tag into
     * an unreadable blur exactly when you need it. A short fixed exposure trades brightness (which
     * gain buys back) for sharpness.
     *
     * <p>Call it once, after the portal is streaming. Blocks briefly.
     */
    /**
     * Stop drawing the camera preview (the AprilTag still runs). The FTC docs list this as the
     * first way to free Control Hub CPU: the preview re-draws every 1280x720 frame with tag
     * outlines, which competes with the OpMode loop. Call at START of a match OpMode; the preview
     * (and the Driver Station camera stream) still works during INIT for checking the camera.
     */
    public void pauseLiveView() {
        if (visionPortal != null) {
            try { visionPortal.stopLiveView(); } catch (RuntimeException ignored) { }
        }
    }

    public void setManualExposure() {
        if (visionPortal == null) return;

        if (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            long deadline = System.currentTimeMillis() + 5000;
            while (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING
                    && System.currentTimeMillis() < deadline) {
                try { Thread.sleep(20); } catch (InterruptedException e) {
                    Thread.currentThread().interrupt();
                    return;
                }
            }
        }

        ExposureControl exposure = visionPortal.getCameraControl(ExposureControl.class);
        if (exposure != null) {
            if (exposure.getMode() != ExposureControl.Mode.Manual) {
                exposure.setMode(ExposureControl.Mode.Manual);
            }
            exposure.setExposure(RobotConstants.Camera.EXPOSURE_MS, TimeUnit.MILLISECONDS);
        }
        GainControl gain = visionPortal.getCameraControl(GainControl.class);
        if (gain != null) gain.setGain(RobotConstants.Camera.GAIN);
    }

    /**
     * Process the newest detections and refresh the field-frame target estimate.
     *
     * @param odometry        already updated this loop
     * @param turretAngleRad  current turret angle; only used if the camera rides on the turret
     */
    /**
     * Convenience overload for a stationary turret, or for test OpModes that do not track the
     * turret's rate. Equivalent to passing a rate of zero, which disables the latency correction
     * on the turret angle -- fine while the turret is not slewing, misleading while it is.
     */
    public void update(PoseSource odometry, double turretAngleRad) {
        update(odometry, turretAngleRad, 0.0);
    }

    public void update(PoseSource odometry, double turretAngleRad, double turretRateRadPerSec) {
        sightingIsNew = false;

        // FIRST, ABOVE EVERY EARLY RETURN. update() returns early in three places -- no cluster
        // in view, the locked cluster briefly hidden, and the same camera frame seen twice -- and
        // those are exactly the frames on which the memory is the thing being used. Book-keeping
        // placed after them would stop accumulating precisely when it matters.
        accumulateMotion(odometry);

        List<AprilTagDetection> detections = aprilTag.getDetections();
        detectionCount = detections.size();

        AprilTagClusterDetection best = null;
        AprilTagClusterDetection sticky = null;

        for (AprilTagDetection detection : detections) {
            // BIOBUZZ CELLs report as clusters. A CELL returns ONE cluster detection when at least
            // one member tag is visible; the member tags do not also appear as singletons. So any
            // singleton we see is something else and is not our target.
            if (!(detection instanceof AprilTagClusterDetection)) continue;

            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            if (cluster.metadata == null || cluster.ftcPose == null) continue;
            if (cluster.percentClusterFound < RobotConstants.Hive.MIN_PERCENT_CLUSTER_FOUND) continue;

            // REJECT THE OPPONENT'S HIVE.
            //
            // Without this the loop keeps whichever cluster has the highest percentClusterFound --
            // not the nearest, and with no alliance check at all. The lens sees 70 degrees and both
            // HIVEs can be in frame from a starting position, so a fully-visible far cluster beats
            // a partly-occluded near one. The ballistics would then solve happily for a target
            // 50-odd inches away at the wrong bearing, and in autonomous there is no driver to
            // notice before all four POLLEN are gone.
            //
            // An explicit TARGET_CLUSTER_SHORT_NAME still wins when set, for bench testing against
            // whichever cluster is to hand.
            String wanted = RobotConstants.Hive.TARGET_CLUSTER_SHORT_NAME;
            if (wanted != null) {
                if (!wanted.equals(cluster.metadata.shortName)) continue;
            } else {
                BiobuzzTags.Cluster known = BiobuzzTags.byShortName(cluster.metadata.shortName);
                // A name we do not recognise degrades to today's permissive behaviour rather than
                // dropping everything, in case a Team Update renames a cluster.
                if (known != null && known.alliance != RobotConstants.alliance) continue;
            }

            // Prefer the sighting built from the most member tags -- its pose is the most stable.
            if (best == null || cluster.percentClusterFound > best.percentClusterFound) {
                best = cluster;
            }
            if (cluster.metadata.shortName.equals(lockedClusterName)) sticky = cluster;
        }

        // STAY ON ONE CLUSTER. Both of an alliance's clusters (e.g. RED SCORING and RED AUDIENCE)
        // can be in frame together, at different places. Picking whichever showed more tags this
        // frame made the aim point jump between them and the turret twitch side to side. Keep the
        // one we are locked on while it is still seen; switch only once it has been gone a while.
        if (sticky != null) {
            best = sticky;
        } else if (best != null && lockedClusterName != null
                && (System.nanoTime() - lastSightingNano) / 1e9 < CLUSTER_SWITCH_SEC) {
            return;   // locked cluster briefly hidden: keep the estimate, don't jump
        }

        if (best == null) return;

        // A different cluster is a different point in space: start fresh, don't blend.
        if (!best.metadata.shortName.equals(lockedClusterName)) {
            lockedClusterName = best.metadata.shortName;
            hasEstimate = false;
        }

        // ACCEPT EACH CAMERA FRAME EXACTLY ONCE.
        //
        // AprilTagProcessorImpl.getDetections() is a bare field read -- the list is replaced only
        // inside processFrame and never cleared -- so it keeps handing back the last frame's
        // detections. The OpMode loop runs near 50 Hz while the tag pipeline at decimation 2
        // manages about 15 fps on a Control Hub, so without this guard everything below runs two
        // to four times per frame, and three separate things go wrong:
        //
        //   1. POSITION_FILTER_ALPHA of 0.35 becomes an effective 0.72 per frame (1 - 0.65^3), so
        //      the filter silently retunes itself whenever loop time changes.
        //   2. lastSightingNano is refreshed on every loop, so getEstimateAgeSec() measures loops
        //      instead of frame age. If the stream stalls with tags in view -- a USB brownout, a
        //      VisionPortal error -- the stale list persists, isSightingLive() never goes false,
        //      and the turret keeps being handed a frozen bearing while telemetry reports READY.
        //   3. The turret-angle correction in AimController compounds one measurement several
        //      times over.
        //
        // T9 and T10 already guard this; the production class did not.
        if (best.frameAcquisitionNanoTime == lastFrameNano) return;
        lastFrameNano = best.frameAcquisitionNanoTime;
        sightingIsNew = true;
        sightingCount++;

        lastRange = best.ftcPose.range;
        lastBearingDeg = best.ftcPose.bearing;
        lastElevationDeg = best.ftcPose.elevation;
        lastPercentFound = best.percentClusterFound;
        lastClusterName = best.metadata.shortName;

        // --- Camera frame -> robot frame -----------------------------------------------------
        // Using range/bearing/elevation rather than raw x/y/z: these three are unambiguously
        // documented (range = line-of-sight distance, +bearing = target is to our LEFT,
        // +elevation = target is ABOVE us) so there is no axis-convention trap.
        double bearing = Math.toRadians(lastBearingDeg);
        // ftcPose.elevation is relative to the camera's optical axis; add the mount tilt.
        // Exact when the tag is centred horizontally (which the turret drives toward).
        double elevation = Math.toRadians(lastElevationDeg + RobotConstants.Camera.PITCH_DEG);

        double horizontalRange = lastRange * Math.cos(elevation);
        double heightAboveCamera = lastRange * Math.sin(elevation);

        // LATENCY-MATCH THE TURRET ANGLE, not just the chassis pose.
        //
        // The pose below is carefully interpolated to frameAcquisitionNanoTime, but the turret
        // angle arrives as "the angle now" while `bearing` came from a frame 30-100 ms old. On a
        // turret-mounted camera that mismatch is the dominant error, because the turret is the
        // thing that is slewing: it counter-rotates continuously to hold a field bearing whenever
        // the chassis turns. At 0.67 rad/s and 70 ms that is 2.7 degrees, which displaces a target
        // at 100 in by 4.7 in; at full power it is 9.4 degrees and 16 in.
        //
        // And it is a BIAS in the slew direction, not noise, so POSITION_FILTER_ALPHA does not
        // remove it -- it feeds the commanded azimuth, the dead-reckoning bridge, and the
        // "absolute" turret-angle measurement derived from this estimate.
        //
        // Back-propagating by the commanded rate is enough; the latency is a few loops and the
        // rate is already known exactly, since we chose it.
        double latencySec = (System.nanoTime() - best.frameAcquisitionNanoTime) / 1e9;
        if (latencySec < 0 || latencySec > 0.5) latencySec = 0;    // clock glitch, or a stale frame
        double turretThen = turretAngleRad - turretRateRadPerSec * latencySec;

        double cameraYaw = Math.toRadians(RobotConstants.Camera.YAW_DEG);
        if (RobotConstants.Camera.MOUNTED_ON_TURRET) cameraYaw += turretThen;

        double angleInRobotFrame = cameraYaw + bearing;
        // Lens position in the robot frame. On a turret, the lens orbits the pivot.
        double camX = RobotConstants.Camera.X_IN;
        double camY = RobotConstants.Camera.Y_IN;
        if (RobotConstants.Camera.MOUNTED_ON_TURRET) {
            double tc = Math.cos(turretThen), ts = Math.sin(turretThen);
            camX = RobotConstants.Camera.TURRET_PIVOT_X_IN
                + RobotConstants.Camera.X_IN * tc - RobotConstants.Camera.Y_IN * ts;
            camY = RobotConstants.Camera.TURRET_PIVOT_Y_IN
                + RobotConstants.Camera.X_IN * ts + RobotConstants.Camera.Y_IN * tc;
        }
        double robotX = camX + horizontalRange * Math.cos(angleInRobotFrame);
        double robotY = camY + horizontalRange * Math.sin(angleInRobotFrame);
        double robotZ = RobotConstants.Camera.Z_IN + heightAboveCamera;

        // --- Robot frame -> field frame, using the pose from when the shutter opened ----------
        PoseSource.TimedPose then = odometry.getPoseAt(best.frameAcquisitionNanoTime);
        double cos = Math.cos(then.headingRad);
        double sin = Math.sin(then.headingRad);
        double fieldX = then.x + robotX * cos - robotY * sin;
        double fieldY = then.y + robotX * sin + robotY * cos;
        double fieldZ = robotZ + RobotConstants.Hive.AIM_Z_BIAS_IN;

        // --- Blend into the running estimate --------------------------------------------------
        if (!hasEstimate) {
            targetFieldX = fieldX;
            targetFieldY = fieldY;
            targetFieldZ = fieldZ;
            hasEstimate = true;
        } else {
            double a = RobotConstants.Hive.POSITION_FILTER_ALPHA;
            targetFieldX += a * (fieldX - targetFieldX);
            targetFieldY += a * (fieldY - targetFieldY);
            targetFieldZ += a * (fieldZ - targetFieldZ);
        }
        lastSightingNano = System.nanoTime();

        // The memory is re-latched here: the drift clock restarts from a confirmed sighting.
        latchNano = lastSightingNano;
        pathSinceLatchIn = 0;
        netTurnSinceLatchRad = 0;
        sightingsSinceLatch++;
    }

    /**
     * Accumulate how far the robot has driven and turned since the last confirmed sighting.
     *
     * <p>This is what replaces the old 1.5 s clock. For a target that does not move, wall-clock
     * age says nothing; what degrades the remembered bearing is odometry error accumulated since
     * the latch, and that is driven by path length and NET rotation.
     */
    private void accumulateMotion(PoseSource odo) {
        double x = odo.getX(), y = odo.getY(), h = odo.getHeadingRad();
        if (odoPrimed) {
            pathSinceLatchIn += Math.hypot(x - lastOdoX, y - lastOdoY);
            // SIGNED, so counter-turns cancel -- see HEAD_DRIFT_PER_RAD. getHeadingRad() is
            // wrapped to +/-pi, so the delta has to be unwrapped before it is summed.
            netTurnSinceLatchRad += Ballistics.wrapRad(h - lastOdoHeading);
        }
        lastOdoX = x;
        lastOdoY = y;
        lastOdoHeading = h;
        odoPrimed = true;
        rangeToLatchIn = hasEstimate ? Math.hypot(targetFieldX - x, targetFieldY - y) : 0;
    }

    /** Seconds since the last confirmed sighting re-latched the memory. */
    public double getLatchAgeSec() {
        return hasEstimate ? (System.nanoTime() - latchNano) / 1e9 : Double.POSITIVE_INFINITY;
    }

    /** Path driven, inches, since the latch. */
    public double getPathSinceLatchIn() { return pathSinceLatchIn; }

    /** Net rotation, degrees, since the latch. */
    public double getNetTurnSinceLatchDeg() { return Math.toDegrees(netTurnSinceLatchRad); }

    /**
     * How far sideways the ball is expected to miss at the CELL, inches, purely from odometry
     * error accumulated since the latch. Zero the instant a sighting lands.
     */
    public double getDriftLateralIn() {
        if (!hasEstimate) return Double.POSITIVE_INFINITY;
        double age = getLatchAgeSec();
        double posIn = RobotConstants.Hive.POS_DRIFT_PER_INCH * pathSinceLatchIn
                     + RobotConstants.Hive.POS_DRIFT_PER_SEC * age;
        double headRad = RobotConstants.Hive.HEAD_DRIFT_PER_RAD * Math.abs(netTurnSinceLatchRad)
                       + RobotConstants.Hive.HEAD_DRIFT_PER_SEC * age;
        return posIn + headRad * rangeToLatchIn;
    }

    /**
     * Inches of lateral drift that still leave a makeable shot AT THIS RANGE.
     *
     * <p>Range-dependent on purpose. The turret's angular tolerance costs more inches the further
     * the CELL is (R * tan(TOLERANCE_RAD)), so a fixed budget is too generous far away and too
     * mean up close. The three error sources are added in quadrature against the CELL's acceptance
     * half-width. A NEGATIVE result means the shot cannot close at this range even with perfect
     * odometry -- which is itself worth knowing, and is reported as a zero budget.
     */
    public double getFireDriftBudgetIn() {
        double r = rangeToLatchIn > 0 ? rangeToLatchIn : lastRange;
        // The turret's share is now scheduled by range (Turret.fireToleranceRad), so this comes
        // out at a constant FIRE_SHARE_IN at every distance rather than eating the whole budget
        // far away. Mirrored here rather than called, to keep HiveTracker free of Turret.
        double turretShare = Math.min(RobotConstants.Hive.CELL_ACCEPTANCE_IN,
                r * Math.tan(Range.clip(Math.atan(RobotConstants.Turret.FIRE_SHARE_IN / Math.max(1, r)),
                        RobotConstants.Turret.FIRE_TOL_MIN_RAD,
                        RobotConstants.Turret.FIRE_TOL_MAX_RAD)));
        double sq = RobotConstants.Hive.CELL_ACCEPTANCE_IN * RobotConstants.Hive.CELL_ACCEPTANCE_IN
                - turretShare * turretShare
                - RobotConstants.Hive.BALLISTIC_SHARE_IN * RobotConstants.Hive.BALLISTIC_SHARE_IN;
        return sq <= 0 ? 0 : Math.sqrt(sq);
    }

    /** Which of the four target states is live right now. */
    public TargetState getState() {
        if (!hasEstimate) return TargetState.NONE;
        if (getEstimateAgeSec() <= RobotConstants.Hive.LIVE_SEC) return TargetState.LIVE;
        if (getLatchAgeSec() > RobotConstants.Hive.MEMORY_MAX_SEC) return TargetState.NONE;
        double d = getDriftLateralIn();
        if (d <= getFireDriftBudgetIn()) return TargetState.MEMORY;
        if (d <= RobotConstants.Hive.AIM_DRIFT_BUDGET_IN) return TargetState.MEMORY_STALE;
        return TargetState.NONE;
    }

    /** Worth pointing the turret at and spinning the wheel for. */
    public boolean hasAimPoint() { return getState() != TargetState.NONE; }

    /** Good enough to release a ball at. */
    public boolean hasFirableTarget() {
        TargetState s = getState();
        return s == TargetState.LIVE || s == TargetState.MEMORY;
    }

    /** One line for the gunner: which state, and why. */
    public String getStateText() {
        switch (getState()) {
            case LIVE:
                return String.format("LIVE  %s  %.0f in", lastClusterName, lastRange);
            case MEMORY:
                return String.format("MEMORY %.1fs  drift %.1f of %.1f in  (ok to shoot)",
                        getLatchAgeSec(), getDriftLateralIn(), getFireDriftBudgetIn());
            case MEMORY_STALE:
                return String.format("MEMORY DRIFTED %.1f in -- aiming only, drive closer",
                        getDriftLateralIn());
            default:
                return "NO TARGET";
        }
    }

    /**
     * True if we have an estimate recent enough to shoot at. Inside this window the estimate is
     * carried by odometry even with no camera sighting at all.
     */
    /**
     * Kept as the FIRE gate so every existing caller stays safe. New code should say which it
     * means: {@link #hasAimPoint()} to point and spin up, {@link #hasFirableTarget()} to shoot.
     */
    public boolean hasTarget() { return hasFirableTarget(); }

    /** Seconds since the last accepted sighting. */
    public double getEstimateAgeSec() {
        if (!hasEstimate) return Double.POSITIVE_INFINITY;
        return (System.nanoTime() - lastSightingNano) / 1e9;
    }

    /** True if the camera is seeing the target right now, as opposed to dead-reckoning it. */
    public boolean isSightingLive() { return getEstimateAgeSec() < 0.25; }

    /**
     * True only on the loop that first folded in a given camera frame.
     *
     * <p>Gate anything that should happen once per sighting on this, not on
     * {@link #isSightingLive()}. "Live" is a 250 ms age window and stays true across several loops
     * of the same frame, so using it to feed a controller re-asserts one measurement repeatedly
     * and keeps the consumer's own freshness clock alive with stale data.
     */
    public boolean isNewSighting() { return sightingIsNew; }

    /**
     * {@code frameAcquisitionNanoTime} of the most recent accepted sighting -- when the shutter
     * opened, in the {@code System.nanoTime()} base. Pass this as the measurement time so a
     * consumer's freshness window measures the age of the <i>sighting</i>, not of the call.
     */
    public long getLastFrameNano() { return lastFrameNano; }

    /** Increments once per accepted camera frame. */
    public long getSightingCount() { return sightingCount; }

    public double getTargetFieldX() { return targetFieldX; }
    public double getTargetFieldY() { return targetFieldY; }
    public double getTargetFieldZ() { return targetFieldZ; }

    /**
     * Throw away the estimate. Do this when the HIVE tips, or at the start of TeleOp, so a stale
     * pre-tip position cannot drag the aim.
     */
    public void resetEstimate() {
        hasEstimate = false;
        lockedClusterName = null;
        pathSinceLatchIn = 0;
        netTurnSinceLatchRad = 0;
        sightingsSinceLatch = 0;
    }

    public int getSightingsSinceLatch() { return sightingsSinceLatch; }

    /** The cluster currently aimed at, or null. */
    public String getLockedClusterName() { return lockedClusterName; }

    // Telemetry accessors.
    public double getLastRange() { return lastRange; }
    public double getLastBearingDeg() { return lastBearingDeg; }
    public double getLastElevationDeg() { return lastElevationDeg; }
    public int getLastPercentFound() { return lastPercentFound; }
    public String getLastClusterName() { return lastClusterName; }
    public int getDetectionCount() { return detectionCount; }
    public List<AprilTagDetection> getRawDetections() { return aprilTag.getDetections(); }

    public void close() { if (visionPortal != null) visionPortal.close(); }

    public VisionPortal getVisionPortal() { return visionPortal; }
}
