package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystems.PoseSource;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.Ballistics;
import org.firstinspires.ftc.teamcode.util.BallType;

/**
 * Aim the turret and the flywheel from <b>odometry alone</b>. No camera, no AprilTags, no vision.
 *
 * <h2>Why this exists</h2>
 * The camera broke. {@link AimController} cannot run without one: it is built around a
 * {@code HiveTracker}, every aim point comes from a cluster sighting, and with no sighting there is
 * no range, so no ballistic solution, so no RPM is ever commanded and the fire gate never opens.
 * Rather than bolt a camera-less mode onto the controller that scores -- and risk the shooting the
 * team has spent a week getting right -- this is a separate, additive class. <b>Nothing in
 * AimController, Turret, Shooter, Feeder or HiveTracker is touched.</b> When the camera comes back,
 * stop using the two OdomAim OpModes and everything is exactly as it was.
 *
 * <h2>How it aims</h2>
 * The vision path measures where the CELL is. This path is <i>told</i> where the CELL is, once, and
 * then works out the turret angle and the range from the robot's own pose:
 *
 * <pre>
 *   muzzle (field) = robot pose + the muzzle offset, rotated by heading
 *   azimuth        = atan2(cellY - muzzleY, cellX - muzzleX)
 *   range          = hypot(those)            -> Ballistics -> RPM
 * </pre>
 *
 * That is the same {@link Ballistics#solve} call the vision path makes; the only difference is
 * where the target coordinate comes from. So the RPM table, the hood model, the ball type and the
 * moving-shot lead all behave identically.
 *
 * <h2>What this costs you, stated plainly</h2>
 * Vision corrects two errors that odometry cannot:
 * <ol>
 *   <li><b>Turret drift.</b> The turret is two continuous-rotation servos with <b>no position
 *       sensor</b>. Its angle is dead-reckoned from the rate it was commanded, and the only thing
 *       that ever corrected it was an AprilTag sighting. With no camera, that correction is gone --
 *       the longer the match runs and the more the turret slews, the further the real azimuth is
 *       from the believed one. This is the dominant error here, not odometry.</li>
 *   <li><b>A wrong CELL position.</b> Vision re-measures the HIVE every frame, which is why it
 *       survives the HIVE being bi-stable and relocating on a tip. Here the CELL is a constant: if
 *       it is 4 inches out, every shot is 4 inches out, and a tip moves it with nothing to notice.</li>
 * </ol>
 *
 * <p>So this is a <b>backup</b>, and it needs the gunner's trim. {@link #nudgeAimTrimDeg} and
 * {@link #nudgeRpmTrim} are not a nicety here the way they are on the vision path -- they are the
 * only feedback loop left. Expect to re-trim as the match goes on.
 *
 * <h2>Firing is NOT gated on a sighting any more, and that is the dangerous part</h2>
 * On the vision path {@code isReadyToFire()} requires {@code hiveTracker.hasTarget()}, so the robot
 * physically cannot fire at a guess. Here there is nothing to require. {@link #isReadyToFire()}
 * checks the flywheel and the turret's own settling, and then it will happily fire at whatever
 * coordinate it was given. <b>Point it at a wall and it will shoot the wall at the correct speed.</b>
 * Check the CELL coordinate on the screen before every match.
 */
public class OdomAim {

    // ==============================================================================================
    // Where the CELL is. Static so it survives between OpModes, like RobotConstants.alliance.
    // ==============================================================================================

    /**
     * The CELL's field position, inches. Static on purpose: teach it once in TeleOp and the auto
     * picks up the same number without re-teaching, because the SDK keeps the class loaded between
     * OpMode runs. It is also why {@link #isTaught()} exists -- a value left over from a previous
     * session is indistinguishable from a fresh one, so the screen always says which it is.
     */
    public static double cellX = RobotConstants.Hive.NOMINAL_FIELD_X;
    public static double cellY = RobotConstants.Hive.NOMINAL_FIELD_Y;

    /**
     * CELL opening height above the tiles, inches.
     *
     * <p>The vision path gets this from the cluster pose. Here it has to be stated. The team
     * measured <b>43 in from the muzzle to the CELL floor</b>, and {@code MUZZLE_Z_IN} is 14, so the
     * opening centre sits somewhere near 50 in. Measure it rather than trusting this.
     */
    public static double cellZ = 50.0;

    /** True once {@link #markCellAhead} has been used this session, so the screen can say so. */
    public static boolean taught;

    /**
     * How far in front of the robot's CENTRE the CELL is when you press MARK.
     *
     * <p>The teach-in procedure: drive the robot square up to the HIVE until it is touching, then
     * press MARK. The CELL is then recorded at this distance straight ahead of the robot, at the
     * heading odometry reports. 18 in is half an 18 in robot plus a little; <b>measure yours</b>
     * from robot centre to the CELL opening with the robot touching the HIVE.
     */
    public static double markAheadIn = 18.0;

    /**
     * Record the CELL as a point {@link #markAheadIn} straight ahead of the robot right now.
     *
     * <p>This is the whole calibration, and it needs no camera and no tape measure of the field --
     * only one measurement of your own robot. Odometry knows where the robot is; you supply "the
     * CELL is right in front of me"; the two together give a field coordinate.
     */
    public static void markCellAhead(PoseSource odometry) {
        double h = odometry.getHeadingRad();
        cellX = odometry.getX() + markAheadIn * Math.cos(h);
        cellY = odometry.getY() + markAheadIn * Math.sin(h);
        taught = true;
    }

    /** Put the CELL back to the (unverified) nominal constant and forget the teach-in. */
    public static void forgetCell() {
        cellX = RobotConstants.Hive.NOMINAL_FIELD_X;
        cellY = RobotConstants.Hive.NOMINAL_FIELD_Y;
        taught = false;
    }

    public static boolean isTaught() { return taught; }

    // ==============================================================================================

    private final PoseSource odometry;
    private final Turret turret;
    private final Shooter shooter;

    private Ballistics.Solution solution = new Ballistics.Solution();
    private BallType ball = BallType.POLLEN;
    private boolean aimingEnabled, flywheelEnabled = true, leadEnabled;
    private double aimTrimRad, rpmTrim;
    private double manualTurretPower;

    public OdomAim(PoseSource odometry, Turret turret, Shooter shooter) {
        this.odometry = odometry;
        this.turret = turret;
        this.shooter = shooter;
    }

    // ==============================================================================================
    // The loop
    // ==============================================================================================

    /** Call once per loop, after odometry has updated. */
    public void update() {
        if (!aimingEnabled) {
            shooter.idle();
            turret.update(odometry.getHeadingVelRad());
            return;
        }

        // By hand: the gunner owns the turret, exactly as ApexAimTeleOp's driveTurret does. Note
        // this SKIPS turret.update() -- setRawPower and the control loop must not both drive the
        // servos in the same iteration.
        if (manualTurretPower != 0) {
            turret.setRawPower(manualTurretPower);
            if (flywheelEnabled && solution.valid) shooter.setTargetRpm(solution.flywheelRpm + rpmTrim);
            else if (!flywheelEnabled) shooter.idle();
            return;
        }

        double heading = odometry.getHeadingRad();
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);

        // Muzzle in field coordinates. Same offset maths as AimController: the muzzle is not at the
        // tracking point, and at these ranges that is a couple of degrees of aim.
        double ahead = leadEnabled ? RobotConstants.Shoot.RELEASE_LATENCY_SEC : 0;
        double muzzleX = odometry.getX() + odometry.getFieldVelX() * ahead
                + RobotConstants.Shoot.MUZZLE_X_IN * cos - RobotConstants.Shoot.MUZZLE_Y_IN * sin;
        double muzzleY = odometry.getY() + odometry.getFieldVelY() * ahead
                + RobotConstants.Shoot.MUZZLE_X_IN * sin + RobotConstants.Shoot.MUZZLE_Y_IN * cos;

        solution = Ballistics.solve(
                muzzleX, muzzleY, RobotConstants.Shoot.MUZZLE_Z_IN,
                cellX, cellY, cellZ,
                leadEnabled ? odometry.getFieldVelX() : 0,
                leadEnabled ? odometry.getFieldVelY() : 0,
                heading,
                ball);

        // Aim even when the RPM is out of range: "out of range" is a statement about the flywheel,
        // not about where the CELL is, and isReadyToFire() still refuses the shot. solve() leaves
        // fieldAzimuthRad at 0 on its early returns, so fall back to the straight bearing.
        double azimuth = solution.valid
                ? solution.fieldAzimuthRad
                : Math.atan2(cellY - muzzleY, cellX - muzzleX);
        double lead = solution.valid ? solution.leadAngleRad : 0;

        // NO AimOffsetTable and NO AIM_OFFSET_PER_ABS_YAW here, deliberately. Both are calibrations
        // of the VISION path: the angle term is a function of the camera's reported yaw to the CELL
        // face, and with no camera there is no yaw to scale by. Feeding them a zero would silently
        // apply the square-on correction at every angle. The gunner's trim replaces them.
        turret.setTargetFieldAngleRad(azimuth + lead + aimTrimRad, heading);

        if (!flywheelEnabled) {
            shooter.idle();
        } else if (solution.valid) {
            shooter.setTargetRpm(solution.flywheelRpm + rpmTrim);
        } else {
            shooter.setTargetRpm(shooter.getTargetRpm());   // hold the last good speed
        }

        turret.update(odometry.getHeadingVelRad());
    }

    // ==============================================================================================
    // Gates
    // ==============================================================================================

    /**
     * Ready to fire. <b>Note what is missing compared with the vision path:</b> there is no
     * {@code hiveTracker.hasTarget()} term, because there is no tracker. This cannot tell you the
     * aim is right -- only that the wheel is up to speed and the turret has stopped moving.
     */
    public boolean isReadyToFire() {
        return aimingEnabled
                && flywheelEnabled
                && ball.canFire()
                && solution.valid
                && turret.isOnTarget()
                && shooter.isAtSpeed();
    }

    /** The aim half, for the Feeder's between-ball gate. */
    public boolean isAimedForShot() {
        return aimingEnabled && solution.valid && turret.isOnTarget();
    }

    /** One line saying what is blocking the shot. */
    public String getReadinessText() {
        if (!aimingEnabled) return "AIM OFF";
        if (!flywheelEnabled) return "SHOOTER OFF";
        if (manualTurretPower != 0) return "TURRET BY HAND -- LET GO OF THE RIGHT STICK";
        if (!ball.canFire()) return "BALL NOT IDENTIFIED";
        if (!solution.valid) return "NO SOLUTION: " + solution.failReason;
        if (turret.isTargetBeyondLimit()) {
            return String.format("TURRET AT ITS LIMIT (%+.1f deg) -- TURN THE ROBOT",
                    turret.getErrorDeg());
        }
        if (!turret.isOnTarget()) return String.format("TURRET %+.1f deg", turret.getErrorDeg());
        if (!shooter.isAtSpeed()) {
            String fault = shooter.getFaultText();
            if (fault != null) return fault;
            return String.format("SPINNING %+.0f rpm", shooter.getRpmError());
        }
        return "READY (no camera -- the aim is NOT checked)";
    }

    /** Range to the CELL from the muzzle, inches, for the screen. */
    public double getRangeIn() {
        return Math.hypot(cellX - odometry.getX(), cellY - odometry.getY());
    }

    // ==============================================================================================
    // Settings
    // ==============================================================================================

    public void setAimingEnabled(boolean on) { aimingEnabled = on; }
    public boolean isAimingEnabled() { return aimingEnabled; }

    public void setFlywheelEnabled(boolean on) { flywheelEnabled = on; }
    public boolean isFlywheelEnabled() { return flywheelEnabled; }

    public void setLeadEnabled(boolean on) { leadEnabled = on; }
    public boolean isLeadEnabled() { return leadEnabled; }

    public void setAssumedBall(BallType t) { ball = t; }
    public BallType getAssumedBall() { return ball; }

    public void setManualTurretPower(double p) { manualTurretPower = p; }
    public boolean isTurretManual() { return manualTurretPower != 0; }

    /** Swing the aim by hand. +deg = left. This is the only feedback loop left with no camera. */
    public void nudgeAimTrimDeg(double deg) {
        aimTrimRad = Range.clip(aimTrimRad + Math.toRadians(deg),
                Math.toRadians(-25), Math.toRadians(25));
    }

    public double getAimTrimDeg() { return Math.toDegrees(aimTrimRad); }

    /** Add or subtract RPM on top of the ballistic answer. */
    public void nudgeRpmTrim(double rpm) {
        rpmTrim = Range.clip(rpmTrim + rpm, -600, 600);
    }

    public double getRpmTrim() { return rpmTrim; }

    public void clearTrims() { aimTrimRad = 0; rpmTrim = 0; }

    public Ballistics.Solution getSolution() { return solution; }
}
