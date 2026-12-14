package org.firstinspires.ftc.teamcode.subsystems;

import android.util.Size;

import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;
import java.util.concurrent.TimeUnit;

/**
 * Apex Robotics #36674 - Servo turret + Arducam auto-aim.
 *
 * HARDWARE (RobotConstants.Names): TURRET_1, TURRET_2 = two CONTINUOUS servos on one gear (no encoder)
 *                                  WEBCAM = Arducam OV9281 ON THE TURRET, tilted UP 12.5 deg
 *
 * HOW IT AIMS
 *   1. Only NEW camera frames are used. SDK 12: goal tags come back as ONE AprilTagClusterDetection
 *      ("RED SCORING" / "BLUE SCORING"); other tags as AprilTagSingleDetection.
 *   2. Tag position -> horizontal yaw (+ = LEFT), corrected for the 12.5 deg tilt.
 *   3. LAG COMPENSATION: the frame is old by the time we use it, so we subtract how far the
 *      turret has turned since that frame (from the angle estimate). Stops overshoot/wobble.
 *   4. power = kP*yaw + kS kick, ramped (no jerks), stopped inside the deadband.
 *   5. Tag lost -> stop.
 *
 * 180 DEG LIMIT (no encoder -> ESTIMATED angle): angle += power * DEG_PER_SEC_AT_FULL * dt.
 *   Power past MIN/MAX_ANGLE_DEG is blocked, slows near limits. START STRAIGHT AHEAD (= 0 deg),
 *   re-zero when straight ahead. Calibrate DEG_PER_SEC_AT_FULL in T16.
 *
 * SIGN: + servo power = turret LEFT (counter-clockwise from above), tag LEFT of centre = + yaw.
 */
public class TurretAutoAim {

    // ================= CAMERA =================
    public static final double CAMERA_PITCH_DEG = 12.5;   // tilted UP
    /** Arducam horizontal field of view. TUNE if aim is consistently off (check the lens listing). */
    public static double CAMERA_HFOV_DEG = 70.0;
    /** OV9281 modes: 1280x800 / 1280x720 (MJPEG 120 FPS). 640x480 is NOT supported. */
    public static final int CAM_WIDTH = 1280, CAM_HEIGHT = 720;
    /** Short exposure = less motion blur while the turret spins. Set false if the image is too dark. */
    public static boolean USE_MANUAL_EXPOSURE = true;
    public static int EXPOSURE_MS = 6;
    public static int GAIN = 250;

    // ================= SERVOS =================
    // BOTH flipped (Dec 5): with false/false, + power turned the turret RIGHT, which made the
    // odometry aim follow the robot and the camera aim run away from the tag to the 90 deg limit.
    // Flipping BOTH keeps the two servos working together (they don't fight) and makes + = LEFT.
    public static boolean SERVO_1_REVERSED = true;
    public static boolean SERVO_2_REVERSED = true;

    // ================= CONTROL (TUNE) =================
    // Dec 5: SPEED-BASED control (after the video showed hunting at 15 FPS).
    // We ask for a turret SPEED (deg/s) proportional to the error, then convert it to servo power
    // with the calibrated DEG_PER_SEC_AT_FULL. Same behaviour on a slow or a fast turret.
    /** Turret speed per degree of error (deg/s per deg). Higher = snappier, too high = overshoot. */
    public static double AIM_KV = 2.5;
    /** Fastest the turret is asked to turn while aiming, deg/s. */
    public static double AIM_MAX_SPEED = 90;
    /** Smallest power that still moves the servos (beats friction / servo deadband). */
    public static double MIN_POWER = 0.04;
    public static double MAX_POWER = 0.6;
    /** HYSTERESIS: stop once within DEADBAND_DEG, only start again past RESUME_DEG. Kills twitching. */
    public static double DEADBAND_DEG = 1.5;
    public static double RESUME_DEG = 3.5;
    public static double AIM_OFFSET_DEG = 0;  // + aims a bit LEFT of the target
    public static double RAMP_PER_LOOP = 0.08; // max power change per loop (smooth starts)
    public static long LOST_TIMEOUT_MS = 250;
    /** Flip if the turret turns AWAY from the tag (camera upside down / mirrored). */
    public static boolean INVERT_AIM = false;
    /** Lag compensation (uses the turret angle estimate). Only accurate after the speed
     *  calibration (T16 GP2 R2), so it starts OFF. Turn it on once DEG_PER_SEC_AT_FULL is measured. */
    public static boolean LAG_COMP = false;

    // ================= 180 DEG LIMITS (TUNE) =================
    // Real hard stops are ~150-160 deg each side (Dec 5). Soft limit = these minus LIMIT_MARGIN_DEG.
    public static double MIN_ANGLE_DEG = -150;  // furthest RIGHT
    public static double MAX_ANGLE_DEG = 150;   // furthest LEFT
    public static double LIMIT_MARGIN_DEG = 5;
    public static double SLOW_ZONE_DEG = 20;
    public static double DEG_PER_SEC_AT_FULL = 180;   // MEASURE in T16
    public static double SERVO_DEADBAND = 0.03;

    // ================= TARGETS =================
    public enum Target {
        ANY(null, 0, 999), RED_GOAL("RED SCORING", 30, 33), BLUE_GOAL("BLUE SCORING", 42, 45);
        final String cluster; final int lo, hi;
        Target(String cluster, int lo, int hi) { this.cluster = cluster; this.lo = lo; this.hi = hi; }
        boolean matchesId(int id) { return id >= lo && id <= hi; }
        boolean matchesCluster(String name) { return cluster == null || cluster.equals(name); }
        public Target next() { return values()[(ordinal() + 1) % values().length]; }
    }

    private final CRServoImplEx s1, s2;
    private final AprilTagProcessor aprilTag;
    private final VisionPortal portal;
    private final double fx, cx, cy;

    private Target target = Target.ANY;
    private boolean hasTarget = false;
    private String targetName = "none";
    private double frameYawDeg = 0;        // yaw measured in the last fresh frame
    private double rawCameraYawDeg = 0;    // straight from the camera, before invert/offset
    private double lastRangeIn = -1;       // horizontal distance to the target, inches (-1 = unknown)
    private boolean freshMeasurement = false;
    private double angleAtFrameDeg = 0;    // turret angle when that frame arrived
    private long lastSeenMs = 0;
    private String exposureStatus = "waiting for camera";
    private boolean exposureDone = false;

    private double angleDeg = 0;           // estimated turret angle, + = LEFT
    private long lastAngleNanos = System.nanoTime();
    private double lastPower = 0;
    private boolean atLimit = false;
    private boolean outOfRange = false;
    private boolean holding = false;        // inside the stop zone (hysteresis)

    /** Turret + camera (camera auto-aim). */
    public TurretAutoAim(HardwareMap hw) { this(hw, true); }

    /** useCamera = false: servos only (odometry aiming). Saves CPU, camera not needed. */
    public TurretAutoAim(HardwareMap hw, boolean useCamera) {
        s1 = hw.get(CRServoImplEx.class, RobotConstants.Names.TURRET_1);
        s2 = hw.get(CRServoImplEx.class, RobotConstants.Names.TURRET_2);
        // T14 can leave a servo's PWM OFF ("limp"). Force full-range PWM back ON.
        s1.setPwmRange(new PwmControl.PwmRange(500, 2500));
        s2.setPwmRange(new PwmControl.PwmRange(500, 2500));
        s1.setPwmEnable();
        s2.setPwmEnable();
        setReversed(SERVO_1_REVERSED, SERVO_2_REVERSED);
        writeServos(0, 0);

        fx = (CAM_WIDTH / 2.0) / Math.tan(Math.toRadians(CAMERA_HFOV_DEG / 2.0));
        cx = CAM_WIDTH / 2.0;
        cy = CAM_HEIGHT / 2.0;

        if (!useCamera) {
            aprilTag = null;
            portal = null;
            exposureStatus = "camera off";
            return;
        }

        aprilTag = new AprilTagProcessor.Builder()
                .setDrawTagOutline(true)
                // No factory calibration for the Arducam: give the SDK lens numbers from the FOV
                // so its tag positions match our pixel math.
                .setLensIntrinsics(fx, fx, cx, cy)
                .build();
        aprilTag.setDecimation(3);   // 1280x720 is big: decimate to keep the frame rate up

        portal = new VisionPortal.Builder()
                .setCamera(hw.get(WebcamName.class, RobotConstants.Names.WEBCAM))
                .setCameraResolution(new Size(CAM_WIDTH, CAM_HEIGHT))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .addProcessor(aprilTag)
                .build();
    }

    public void setTarget(Target t) { target = t; }
    public Target getTarget() { return target; }

    // ======================================================================================
    // VISION
    // ======================================================================================

    /** Call every loop. */
    public void updateVision() {
        if (portal == null) return;
        trySetExposure();

        List<AprilTagDetection> fresh = aprilTag.getFreshDetections();   // null = no new frame
        if (fresh != null) {
            Double bestYaw = null;
            String bestName = null;
            double bestRange = -1;
            for (AprilTagDetection d : fresh) {
                Double yaw = null;
                String name = null;
                double range = -1;
                if (d instanceof AprilTagClusterDetection) {
                    AprilTagClusterDetection c = (AprilTagClusterDetection) d;
                    if (c.metadata == null || c.ftcPose == null) continue;
                    if (!target.matchesCluster(c.metadata.shortName)) continue;
                    yaw = poseToYawDeg(c.ftcPose.x, c.ftcPose.y, c.ftcPose.z);
                    range = horizRangeIn(c.ftcPose.x, c.ftcPose.y, c.ftcPose.z);
                    name = c.metadata.shortName;
                } else if (d instanceof AprilTagSingleDetection) {
                    AprilTagSingleDetection t = (AprilTagSingleDetection) d;
                    if (!target.matchesId(t.id)) continue;
                    yaw = (t.ftcPose != null) ? poseToYawDeg(t.ftcPose.x, t.ftcPose.y, t.ftcPose.z)
                                              : pixelToYawDeg(t.center.x, t.center.y);
                    if (t.ftcPose != null) range = horizRangeIn(t.ftcPose.x, t.ftcPose.y, t.ftcPose.z);
                    name = "ID " + t.id;
                }
                if (yaw == null) continue;
                if (bestYaw == null || Math.abs(yaw) < Math.abs(bestYaw)) { bestYaw = yaw; bestName = name; bestRange = range; }
            }
            if (bestYaw != null) {
                rawCameraYawDeg = bestYaw;
                frameYawDeg = (INVERT_AIM ? -bestYaw : bestYaw) + AIM_OFFSET_DEG;
                angleAtFrameDeg = angleDeg;          // remember where the turret was for this frame
                targetName = bestName;
                lastRangeIn = bestRange;
                freshMeasurement = true;
                scanDir = frameYawDeg >= 0 ? 1 : -1;   // if we lose it, start searching that way
                lastWantedAbsDeg = angleAtFrameDeg + frameYawDeg;
                flipping = false;
                flipUsed = false;
                lastSeenMs = System.currentTimeMillis();
            }
        }
        hasTarget = System.currentTimeMillis() - lastSeenMs < LOST_TIMEOUT_MS;
    }

    /** Yaw to the target RIGHT NOW = yaw in the frame minus how far we've turned since. */
    public double getYawDeg() {
        return LAG_COMP ? frameYawDeg - (angleDeg - angleAtFrameDeg) : frameYawDeg;
    }

    /** Horizontal (floor) distance to the target in inches, corrected for camera pitch. */
    private double horizRangeIn(double x, double y, double z) {
        double p = Math.toRadians(CAMERA_PITCH_DEG);
        double fwdHoriz = y * Math.cos(p) - z * Math.sin(p);
        return Math.hypot(x, fwdHoriz);
    }

    private double poseToYawDeg(double x, double y, double z) {
        double p = Math.toRadians(CAMERA_PITCH_DEG);
        double fwdHoriz = y * Math.cos(p) - z * Math.sin(p);
        return Math.toDegrees(Math.atan2(-x, fwdHoriz));
    }

    private double pixelToYawDeg(double u, double v) {
        double right = (u - cx) / fx;
        double up = -(v - cy) / fx;
        double p = Math.toRadians(CAMERA_PITCH_DEG);
        double fwdHoriz = Math.cos(p) - up * Math.sin(p);
        return Math.toDegrees(Math.atan2(-right, fwdHoriz));
    }

    /** Short exposure once the camera is streaming. Never crashes if the camera refuses. */
    private void trySetExposure() {
        if (exposureDone || !USE_MANUAL_EXPOSURE) return;
        if (portal.getCameraState() != VisionPortal.CameraState.STREAMING) return;
        exposureDone = true;
        try {
            ExposureControl exposure = portal.getCameraControl(ExposureControl.class);
            if (exposure.getMode() != ExposureControl.Mode.Manual) exposure.setMode(ExposureControl.Mode.Manual);
            exposure.setExposure(EXPOSURE_MS, TimeUnit.MILLISECONDS);
            GainControl gain = portal.getCameraControl(GainControl.class);
            if (gain != null) gain.setGain(GAIN);
            exposureStatus = "manual " + EXPOSURE_MS + " ms";
        } catch (Exception e) {
            exposureStatus = "auto (camera refused manual)";
        }
    }

    // ======================================================================================
    // CONTROL
    // ======================================================================================

    /** Auto-aim one step. Returns true when aimed. */
    public boolean aim() {
        if (!hasTarget) { holding = false; setPower(0); return false; }
        double yaw = getYawDeg();

        // target is past a limit -> park at the limit and tell the driver to turn the robot
        double wanted = angleDeg + yaw;
        outOfRange = wanted > MAX_ANGLE_DEG - LIMIT_MARGIN_DEG || wanted < MIN_ANGLE_DEG + LIMIT_MARGIN_DEG;

        if (holding && Math.abs(yaw) < RESUME_DEG) { setPower(0); return true; }
        if (Math.abs(yaw) <= DEADBAND_DEG) { holding = true; setPower(0); return true; }
        holding = false;
        double p = speedToPower(yaw);
        // ramp: limit how fast power can change (but always allow slowing down / stopping)
        if (Math.abs(p) > Math.abs(lastPower) || Math.signum(p) != Math.signum(lastPower)) {
            p = Math.max(lastPower - RAMP_PER_LOOP, Math.min(lastPower + RAMP_PER_LOOP, p));
        }
        setPower(p);
        return false;
    }

    // ================= SCAN (tag not visible) =================
    /** Sweep speed while searching, deg/s. Slow enough that the 15 FPS camera doesn't miss the tag. */
    public static double SCAN_SPEED_DEG_S = 45;
    /** Sweep between -SCAN_LIMIT_DEG and +SCAN_LIMIT_DEG (estimated). */
    public static double SCAN_LIMIT_DEG = 90;   // 180 deg total sweep (90 each side). Max useful: 145.
    /** Wait this long after losing the tag before scanning (ignores short dropouts). */
    public static long SCAN_DELAY_MS = 400;
    private int scanDir = 1;

    // ================= FLIP (goal went past a limit -> spin the long way around) =================
    /** Power for the long-way-around spin. */
    public static double FLIP_POWER = 0.6;
    /** Flip is finished when within this many degrees of the far side. */
    public static double FLIP_DONE_DEG = 8;
    private double lastWantedAbsDeg = 0;   // where the target was (turret frame) at the last sighting
    private boolean flipping = false;
    private double flipTargetDeg = 0;
    private boolean flipUsed = false;      // only one flip per loss (no flip-flopping)

    public enum SearchState { WAITING, FLIPPING, SCANNING }
    private SearchState searchState = SearchState.WAITING;

    /**
     * Call every loop while hasTarget() is false.
     *   - short dropout          -> hold still (WAITING)
     *   - target left PAST a limit -> spin the long way around to the other limit (FLIPPING);
     *                               as the robot keeps turning the goal shows up there
     *   - otherwise              -> sweep left/right (SCANNING)
     */
    public SearchState searchStep() {
        if (msSinceSeen() < SCAN_DELAY_MS && !flipping) { setPower(0); return searchState = SearchState.WAITING; }

        double hi = MAX_ANGLE_DEG - LIMIT_MARGIN_DEG, lo = MIN_ANGLE_DEG + LIMIT_MARGIN_DEG;
        if (!flipping && !flipUsed) {
            int exitSide = lastWantedAbsDeg > hi ? 1 : lastWantedAbsDeg < lo ? -1 : 0;
            if (exitSide != 0) {
                flipping = true;
                flipUsed = true;
                flipTargetDeg = exitSide > 0 ? lo + FLIP_DONE_DEG : hi - FLIP_DONE_DEG;  // the far side
            }
        }
        if (flipping) {
            double err = flipTargetDeg - angleDeg;
            if (Math.abs(err) <= FLIP_DONE_DEG) {
                flipping = false;
                scanDir = flipTargetDeg > 0 ? -1 : 1;   // then sweep back toward the middle
                setPower(0);
            } else {
                holding = false;
                setPower(Math.copySign(FLIP_POWER, err));
                return searchState = SearchState.FLIPPING;
            }
        }
        scan();
        return searchState = SearchState.SCANNING;
    }

    public boolean isFlipping() { return flipping; }
    /** Where the target was (deg in turret frame, may be past the limits) at the last sighting. */
    public double getLastWantedAbsDeg() { return lastWantedAbsDeg; }

    /**
     * Search for the tag: sweep left/right. Starts toward the side the tag was last seen on.
     * Call when hasTarget() is false. Returns true while actively sweeping.
     */
    public boolean scan() {
        if (msSinceSeen() < SCAN_DELAY_MS && !flipUsed) { setPower(0); return false; }
        holding = false;
        double lim = Math.min(SCAN_LIMIT_DEG, MAX_ANGLE_DEG - LIMIT_MARGIN_DEG);
        if (angleDeg >= lim && scanDir > 0) scanDir = -1;
        if (angleDeg <= -lim && scanDir < 0) scanDir = 1;
        double p = scanDir * Math.max(MIN_POWER, SCAN_SPEED_DEG_S / DEG_PER_SEC_AT_FULL);
        setPower(p);
        if (atLimit) scanDir = -scanDir;          // hit the soft limit -> turn around
        return true;
    }

    /** Milliseconds since the target was last seen (huge if never). */
    public long msSinceSeen() { return lastSeenMs == 0 ? Long.MAX_VALUE / 2 : System.currentTimeMillis() - lastSeenMs; }
    /** +1 = sweeping left, -1 = sweeping right. */
    public int getScanDir() { return scanDir; }

    // ================= ANGLE CONTROL (odometry aiming / go home) =================
    public static double ANGLE_DEADBAND_DEG = 1.5;
    public static double ANGLE_RESUME_DEG = 3.0;   // hysteresis, same idea as the camera aim

    /**
     * Drive the turret to an angle (deg, + = LEFT of straight ahead) using the ESTIMATED turret
     * angle. Clamps to the 180 deg limits. Returns true when there.
     */
    public boolean aimAtAngle(double desiredDeg) {
        integrateAngle();
        double hi = MAX_ANGLE_DEG - LIMIT_MARGIN_DEG, lo = MIN_ANGLE_DEG + LIMIT_MARGIN_DEG;
        outOfRange = desiredDeg > hi || desiredDeg < lo;
        double goal = Math.max(lo, Math.min(hi, desiredDeg));
        double err = goal - angleDeg;
        if (holding && Math.abs(err) < ANGLE_RESUME_DEG) { setPowerNoIntegrate(0); return !outOfRange; }
        if (Math.abs(err) <= ANGLE_DEADBAND_DEG) { holding = true; setPowerNoIntegrate(0); return !outOfRange; }
        holding = false;
        double p = speedToPower(err);
        if (Math.abs(p) > Math.abs(lastPower) || Math.signum(p) != Math.signum(lastPower)) {
            p = Math.max(lastPower - RAMP_PER_LOOP, Math.min(lastPower + RAMP_PER_LOOP, p));
        }
        setPowerNoIntegrate(p);
        return false;
    }

    /** Error (deg) -> wanted turret speed (deg/s) -> servo power, using the calibrated speed. */
    private double speedToPower(double errDeg) {
        double speed = Math.max(-AIM_MAX_SPEED, Math.min(AIM_MAX_SPEED, AIM_KV * errDeg));
        double p = speed / DEG_PER_SEC_AT_FULL;
        if (Math.abs(p) < MIN_POWER) p = Math.copySign(MIN_POWER, errDeg);
        return Math.max(-MAX_POWER, Math.min(MAX_POWER, p));
    }

    /** True when the last aimAtAngle() goal was past the 90 deg limits (driver should turn the robot). */
    public boolean angleOutOfRange() { return outOfRange; }

    /** Turret power, + = LEFT. Updates the angle estimate and enforces the 180 deg limits. */
    public void setPower(double p) {
        integrateAngle();
        setPowerNoIntegrate(p);
    }

    private void setPowerNoIntegrate(double p) {
        double hi = MAX_ANGLE_DEG - LIMIT_MARGIN_DEG;
        double lo = MIN_ANGLE_DEG + LIMIT_MARGIN_DEG;
        atLimit = false;
        if (p > 0) {
            double room = hi - angleDeg;
            if (room <= 0) { p = 0; atLimit = true; }
            else if (room < SLOW_ZONE_DEG) p *= Math.max(0.25, room / SLOW_ZONE_DEG);
        } else if (p < 0) {
            double room = angleDeg - lo;
            if (room <= 0) { p = 0; atLimit = true; }
            else if (room < SLOW_ZONE_DEG) p *= Math.max(0.25, room / SLOW_ZONE_DEG);
        }
        lastPower = p;
        writeServos(p, p);
    }

    /** Raw power to each servo, NO limits, NO angle tracking. Calibration only! */
    public void setRawServoPowers(double p1, double p2) {
        holding = false;
        lastPower = 0;
        lastAngleNanos = System.nanoTime();
        writeServos(p1, p2);
    }

    private void integrateAngle() {
        long now = System.nanoTime();
        double dt = (now - lastAngleNanos) / 1e9;
        lastAngleNanos = now;
        if (dt > 0.2) dt = 0.2;   // a long pause (e.g. init) must not fake a big move
        if (Math.abs(lastPower) > SERVO_DEADBAND) angleDeg += lastPower * DEG_PER_SEC_AT_FULL * dt;
    }

    private void writeServos(double p1, double p2) {
        s1.setPwmEnable(); s2.setPwmEnable();
        s1.setPower(p1);
        s2.setPower(p2);
    }

    public void setReversed(boolean rev1, boolean rev2) {
        SERVO_1_REVERSED = rev1;
        SERVO_2_REVERSED = rev2;
        s1.setDirection(rev1 ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        s2.setDirection(rev2 ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
    }

    public void zero() { angleDeg = 0; angleAtFrameDeg = 0; }
    public void stop() { setPower(0); }
    public void close() { writeServos(0, 0); if (portal != null) portal.close(); }

    // ================= GETTERS =================
    public boolean hasTarget() { return hasTarget; }
    public boolean isAimed() { return hasTarget && (holding || Math.abs(getYawDeg()) <= DEADBAND_DEG); }
    public boolean isOutOfRange() { return hasTarget && outOfRange; }
    public boolean atLimit() { return atLimit; }
    public double getAngleDeg() { return angleDeg; }
    public String getTargetName() { return targetName; }
    /** True ONCE per new camera frame that saw the target (then resets). For goal tracking. */
    public boolean takeFreshMeasurement() {
        boolean f = freshMeasurement;
        freshMeasurement = false;
        return f;
    }
    /** Yaw from the newest frame (invert applied, aim offset NOT applied), deg, + = LEFT. */
    public double getFrameGeomYawDeg() { return frameYawDeg - AIM_OFFSET_DEG; }
    /** Estimated turret angle at the moment that frame arrived, deg. */
    public double getAngleAtFrameDeg() { return angleAtFrameDeg; }
    /** Floor distance to the target from the newest frame, inches. -1 = unknown. */
    public double getLastRangeIn() { return lastRangeIn; }

    /** Camera's own reading: + = tag is LEFT of image centre (before invert/offset/lag comp). */
    public double getRawCameraYawDeg() { return rawCameraYawDeg; }
    public double getPower() { return lastPower; }
    public double getFps() { return portal == null ? 0 : portal.getFps(); }
    public String getExposureStatus() { return exposureStatus; }
    public String servoDebug() {
        return String.format("s1 %.2f pwm=%s | s2 %.2f pwm=%s",
                s1.getPower(), s1.isPwmEnabled() ? "ON" : "OFF",
                s2.getPower(), s2.isPwmEnabled() ? "ON" : "OFF");
    }
}
