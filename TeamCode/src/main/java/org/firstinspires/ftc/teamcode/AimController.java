package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystems.BallSorter;
import org.firstinspires.ftc.teamcode.subsystems.PoseSource;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.BallType;
import org.firstinspires.ftc.teamcode.util.AimOffsetTable;
import org.firstinspires.ftc.teamcode.util.Ballistics;
import org.firstinspires.ftc.teamcode.vision.HiveTracker;

/**
 * Puts the whole shot-on-the-move loop together: where is the target, how fast are we going, what
 * ball is loaded, therefore what turret angle and what flywheel RPM.
 *
 * <h2>The data flow, once per loop</h2>
 * <pre>
 *   Odometry     -> robot pose, field velocity, rotation rate
 *   HiveTracker  -> target position in FIELD coordinates (vision, bridged by odometry)
 *   BallSorter   -> which ball is loaded, hence the RPM conversion to use
 *        |
 *        v
 *   Ballistics.solve(...)  ->  turret angle + flywheel RPM + flight time
 *        |
 *        v
 *   Turret.setTargetFieldAngleRad(...)   Shooter.setTargetRpm(...)
 *        |
 *        v
 *   isReadyToFire()  -- gate the feeder on this, never on a timer
 * </pre>
 *
 * <h2>Why the fire gate has four conditions and not one</h2>
 * A shot taken when any one of these is false is a wasted ball, and on a robot that is also driving
 * it is very easy for one of them to be false without the driver noticing:
 * <ul>
 *   <li>a valid ballistic solution exists (we are in range, turret can reach)</li>
 *   <li>the turret has settled on that angle</li>
 *   <li>the flywheel has settled at that RPM</li>
 *   <li>the target estimate is fresh enough to believe</li>
 * </ul>
 * Let the code check them and light one indicator for the driver. That is the difference between a
 * turret that looks impressive in the pit and one that scores in a match.
 */
public class AimController {

    private final PoseSource odometry;
    private final HiveTracker hiveTracker;
    private final Turret turret;
    private final Shooter shooter;
    private final BallSorter ballSorter;

    private Ballistics.Solution solution = new Ballistics.Solution();
    private boolean aimingEnabled;
    private BallType assumedBall = BallType.POLLEN;

    /** Search state, for finding the HIVE when no sighting is available. */
    private boolean searchEnabled = true;
    private boolean searching;
    private int searchDir = 1;
    private double searchCentreRad;
    private long lostSinceNano;

    /** Shoot-on-the-move lead on/off. Off = aim straight at the target even while driving. */
    private boolean leadEnabled = true;

    /** Driver aim trim, radians, + = left (CCW). Added on top of everything else. */
    private double aimTrimRad;

    /** Manual turret power from a stick; 0 = automatic. Overrides aiming while non-zero. */
    private double manualTurretPower;

    /** RPM to hold while no target has been seen yet, so the wheel is already spinning. */
    private double preSpinRpm;

    public AimController(PoseSource odometry, HiveTracker hiveTracker, Turret turret,
                         Shooter shooter, BallSorter ballSorter) {
        this.odometry = odometry;
        this.hiveTracker = hiveTracker;
        this.turret = turret;
        this.shooter = shooter;
        this.ballSorter = ballSorter;
    }

    /**
     * Turn auto-aim on or off. When off, the turret is parked forward and the flywheel is stopped,
     * so the robot is not burning battery spinning a wheel it is not about to use.
     */
    public void setAimingEnabled(boolean enabled) { aimingEnabled = enabled; }

    private boolean flywheelEnabled = true;
    /** false = flywheel off but the turret keeps tracking the HIVE. Nothing fires while off. */
    public void setFlywheelEnabled(boolean enabled) { flywheelEnabled = enabled; }
    public boolean isFlywheelEnabled() { return flywheelEnabled; }

    public boolean isAimingEnabled() { return aimingEnabled; }

    /**
     * Run one iteration. Expects {@link Odometry#update()}, {@link HiveTracker#update} and
     * {@link BallSorter#update()} to have already run this loop.
     */
    public void update() {
        // Sample the flywheel ONCE per loop. Every Shooter getter below is a pure read of this, so
        // isAtSpeed(), getRpmError() and telemetry can all be called freely without disturbing the
        // averaging window they depend on.
        shooter.update();

        if (!aimingEnabled) {
            // Release the turret servos rather than holding them at neutral. Two CR servos' real
            // stop points never match, so at "zero power" they creep against each other, draw
            // current, and corrupt the dead-reckoned angle while supposedly parked.
            if (turret.isEnabled()) turret.stop();
            // idle(), not stop(): setVelocity(0) actively brakes the wheel despite FLOAT, throwing
            // away stored energy we would only have to pay to rebuild. Idle current is 0.25 A.
            shooter.idle();
            solution = new Ballistics.Solution();
            solution.failReason = "auto-aim off";
            flipping = false;
            return;
        }

        // Aiming just came on, or came back on: re-enable PWM before the first command. The angle
        // estimate survives the disable because nothing coasts -- unlike a motor set to FLOAT.
        if (!turret.isEnabled()) turret.enable();

        // Keep the wheel spinning before the first sighting, so READY comes sooner.
        if (flywheelEnabled && preSpinRpm > 0 && shooter.getTargetRpm() <= 0) shooter.setTargetRpm(preSpinRpm);

        // Which ball are we about to fire? If the sensor sees nothing, keep the flywheel spun up
        // for whatever we last had loaded so the next ball does not wait for a spin-up.
        BallType loaded = ballSorter.getBallType();
        if (loaded != BallType.NONE) assumedBall = loaded;

        // hasAimPoint(), not hasTarget(): the HIVE does not move, so a remembered position is
        // still worth pointing at and spinning the wheel for long after the camera lost it. Only
        // the FIRE gate (isReadyToFire) insists on something better. Before this split, one
        // boolean controlled four unrelated decisions -- compute a solution, drive the turret,
        // command an RPM and allow a shot -- so a 1.5 s dropout lost all four together and the
        // turret started sweeping a target that was exactly where it had always been.
        if (!hiveTracker.hasAimPoint()) {
            solution = new Ballistics.Solution();
            solution.failReason = String.format("no HIVE target (%.1fs stale)",
                    hiveTracker.getEstimateAgeSec());

            // SWEEP TO FIND IT, rather than staring at empty floor.
            //
            // Without this, a turret pointed even slightly wrong never recovers: no sighting means
            // no range, which means no ballistic solution, which means no RPM is ever commanded
            // and the fire gate never opens. In a 30-second autonomous that is the difference
            // between 28 points and 8, and the cause can be as small as the turret having been
            // left a few degrees off before INIT -- which, with no position sensor, is entirely
            // possible and entirely invisible.
            //
            // The sweep is centred on wherever we last had reason to believe the target was: the
            // open-loop pre-aim at init, or the last good aim. The HIVE does not move far, so a
            // narrow arc finds it faster than crossing the whole travel, and the camera rides the
            // turret so sweeping IS searching.
            if (manualTurretPower != 0) {
                // The operator is steering by hand: search from wherever they leave it.
                searchCentreRad = turret.getAngleRad();
                searching = false;
                flipping = false;
            } else if (flipping) {
                // Mid-flip and the HIVE estimate has expired: keep going to the far side anyway.
                // (The old code gave up here and started a small search back at the limit.)
                runFlip(Double.NaN);
                searching = false;
            } else if (searchEnabled) {
                // As the team's working TurretAutoAim did it: hold still through a short dropout,
                // then sweep at a steady, camera-friendly speed, first toward the side the HIVE
                // was last seen on. A fast sweep smears the tags and the camera never catches them.
                if (lostSinceNano == 0) {
                    lostSinceNano = System.nanoTime();
                    searchFull = false;
                    searchReversals = 0;
                }
                double lostSec = (System.nanoTime() - lostSinceNano) / 1e9;
                if (lostSec < RobotConstants.Turret.SCAN_DELAY_SEC) {
                    turret.setTargetAngleRad(turret.getAngleRad());   // hold still
                    searching = false;
                } else {
                    search();
                    searching = true;
                }
            }

            // No solution, so no sweep rate: a stale value would keep driving the turret.
            turret.setTargetRateRadPerSec(0);
            driveTurret();
            return;
        }
        searching = false;
        lostSinceNano = 0;
        // Remember where the target actually was, so a later dropout searches near it, starting
        // toward the side it was on (+ bearing = left).
        searchCentreRad = turret.getAngleRad();
        searchDir = hiveTracker.getLastBearingDeg() >= 0 ? 1 : -1;

        // Muzzle position in field coordinates. The muzzle is offset from the tracking point, and
        // at typical turret offsets that is a couple of degrees of aim at mid-range -- worth doing.
        double heading = odometry.getHeadingRad();
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        // While driving, aim from where the robot WILL be when the ball actually leaves (the
        // belt takes ~0.1 s to carry it into the wheel), not from where it is now.
        double ahead = leadEnabled ? RobotConstants.Shoot.RELEASE_LATENCY_SEC : 0;

        // THE VELOCITY THE BALL WILL ACTUALLY INHERIT, which is the velocity at RELEASE, not now.
        // The belt takes RELEASE_LATENCY_SEC to carry the ball into the wheel, and a mecanum
        // accelerates hard: at 150 in/s^2 over 0.10 s the velocity is 15 in/s different by the
        // time the ball leaves, which at 65 in is over 10 inches of lateral miss. It is systematic
        // in the direction of acceleration, so it reads as "it misses whenever I am on the sticks"
        // rather than as scatter.
        //
        // Clamped because acceleration is a differentiated velocity and so the noisiest number in
        // the chain. The clamp bounds the DAMAGE: at worst this term is as wrong as omitting it
        // was, never worse.
        double clamp = RobotConstants.Shoot.ACCEL_LEAD_CLAMP_IN_S;
        double relVx = odometry.getFieldVelX()
                + (leadEnabled ? Range.clip(odometry.getFieldAccelX() * ahead, -clamp, clamp) : 0);
        double relVy = odometry.getFieldVelY()
                + (leadEnabled ? Range.clip(odometry.getFieldAccelY() * ahead, -clamp, clamp) : 0);

        double muzzleFieldX = odometry.getX() + relVx * ahead
                + RobotConstants.Shoot.MUZZLE_X_IN * cos - RobotConstants.Shoot.MUZZLE_Y_IN * sin;
        double muzzleFieldY = odometry.getY() + relVy * ahead
                + RobotConstants.Shoot.MUZZLE_X_IN * sin + RobotConstants.Shoot.MUZZLE_Y_IN * cos;

        solution = Ballistics.solve(
                muzzleFieldX, muzzleFieldY, RobotConstants.Shoot.MUZZLE_Z_IN,
                hiveTracker.getTargetFieldX(), hiveTracker.getTargetFieldY(),
                hiveTracker.getTargetFieldZ(),
                leadEnabled ? relVx : 0,
                leadEnabled ? relVy : 0,
                heading,
                assumedBall);

        // ---- AIM WHENEVER WE HAVE A TARGET; gate only the RPM on validity ------------------
        //
        // "Out of range" is a statement about the flywheel, not about where the target is. The
        // azimuth and the camera-frame bearing are perfectly good aiming errors when the required
        // RPM happens to exceed the shooter, and isReadyToFire() still refuses the shot.
        //
        // Withholding the aim was actively worse than useless: isVisionFresh() stays true for
        // VISION_FRESH_SEC after the last feed, so the turret kept driving on the frozen error and
        // then stepped discontinuously to a targetAngleRad last written at some earlier chassis
        // heading. Crossing in and out of range therefore made the turret lunge and re-slew each
        // time, which on a turret-mounted camera is also what loses the tag.
        //
        // solve() leaves fieldAzimuthRad and leadAngleRad at 0 on its early returns, so an invalid
        // solution falls back to the straight bearing rather than trusting those fields.
        // Measured aim offset for this distance (T23) plus the gunner's live trim.
        double dist = solution.tableDistanceIn > 0 ? solution.tableDistanceIn : hiveTracker.getLastRange();
        offsetRad = AimOffsetTable.radAt(dist);
        double trim = aimTrimRad + offsetRad;

        double aimAzimuth, aimLead;
        if (solution.valid) {
            aimAzimuth = solution.fieldAzimuthRad;
            aimLead = solution.leadAngleRad;
            shooter.setTargetRpm(solution.flywheelRpm);
        } else {
            aimAzimuth = Math.atan2(hiveTracker.getTargetFieldY() - muzzleFieldY,
                                    hiveTracker.getTargetFieldX() - muzzleFieldX);
            aimLead = 0;
            // Hold the last good speed so we are ready the moment we are back in range.
            shooter.setTargetRpm(shooter.getTargetRpm());
        }
        // Shooter switched off by the gunner: coast the wheel but keep tracking, so the turret
        // is already on target when it comes back.
        if (!flywheelEnabled) shooter.idle();

        // Cancel the bearing sweep caused by translating past the target. Without this a
        // proportional turret loop holds a standing error of (sweep rate / KP_RATE) for the whole
        // time the robot is moving -- 13 degrees at 65 in and 40 in/s.
        turret.setTargetRateRadPerSec(solution.valid ? solution.azimuthRateRadPerSec : 0);
        turret.setTargetRangeIn(dist);

        turret.setTargetFieldAngleRad(aimAzimuth + trim, heading);

        // ---- Vision closes the turret loop, and also measures the turret -------------------
        //
        // The camera is bolted to the turret, so the target's bearing in the CAMERA frame is
        // already the aiming error -- no turret angle needed. Handing that to the turret takes the
        // dead-reckoned estimate out of the aiming path, which matters because the estimate is the
        // one number on this robot with no sensor behind it.
        //
        // ONCE PER CAMERA FRAME, not once per loop. isSightingLive() is a 250 ms age window and
        // stays true across several loops of the same detection, so gating on it re-asserted one
        // measurement repeatedly, kept the turret's own freshness watchdog alive with stale data,
        // and compounded a single correctAngleFromVision measurement three or four times over.
        if (hiveTracker.isNewSighting()) {
            // ftcPose.bearing is positive when the target is to our LEFT, the same sign as a CCW
            // turret rotation, so it passes through unflipped. The lead is ADDED because
            // leadAngleRad is (virtual - actual) and the bearing points at the actual target:
            // rotate by the bearing to reach the target, then by the lead to reach the virtual one
            // we must shoot at. It is zero on a stationary robot, which is how the autonomous
            // shoots, so verify its sign while driving rather than parked.
            double bearing = Math.toRadians(hiveTracker.getLastBearingDeg());
            turret.setVisionError(bearing + aimLead + trim, hiveTracker.getLastFrameNano());

            // STALL CHECK. The camera is bolted to the turret, so it is the only thing on this
            // robot that can tell whether the turret actually moved. powerToRate() otherwise
            // credits the estimate with motion for any power above KS, so a jammed ring silently
            // runs the estimate away at up to 76 deg/s until the soft limits kill the power -- a
            // mechanical jam becoming a permanent software lockout, with plausible telemetry.
            turret.checkStall(bearing, hiveTracker.getLastFrameNano(), odometry.getSpeed());

            // And run the relation backwards to measure the turret itself: the target's bearing
            // from the LENS in the robot frame, minus the camera-frame bearing, minus the fixed
            // mount yaw, is where the turret is pointing.
            //
            // This must be the exact inverse of HiveTracker's forward transform or it injects a
            // bias on every loop of every slew. Two terms are easy to drop and both matter: the
            // lens ORBITS the turret axis, so the bearing has to be taken from the lens position
            // rather than the robot origin, and Camera.YAW_DEG is part of cameraYaw there too.
            // With the current mount (YAW 0, pivot at the origin, Y_IN 0) the orbit term vanishes
            // when the target is centred, but it reaches ~1.6 deg at 100 in and ~3.7 deg at 40 in
            // with the tag at the edge of frame.
            // The turret angle AS OF THE FRAME, not now. HiveTracker built the field estimate
            // with the back-propagated angle; evaluating the inverse at the current angle instead
            // leaves -(turret rate x latency) in the residual, which is a bias in the slew
            // direction rather than noise, so the complementary filter cannot remove it -- it just
            // drags the estimate against every slew.
            double camLatencySec = Range.clip(
                    (System.nanoTime() - hiveTracker.getLastFrameNano()) / 1e9, 0, 0.5);
            double turretNow = turret.getAngleRad() - turret.getRateRadPerSec() * camLatencySec;
            double camXr = RobotConstants.Camera.X_IN;
            double camYr = RobotConstants.Camera.Y_IN;
            if (RobotConstants.Camera.MOUNTED_ON_TURRET) {
                double tc = Math.cos(turretNow), ts = Math.sin(turretNow);
                camXr = RobotConstants.Camera.TURRET_PIVOT_X_IN
                        + RobotConstants.Camera.X_IN * tc - RobotConstants.Camera.Y_IN * ts;
                camYr = RobotConstants.Camera.TURRET_PIVOT_Y_IN
                        + RobotConstants.Camera.X_IN * ts + RobotConstants.Camera.Y_IN * tc;
            }
            // Lens position in FIELD coordinates.
            double lensFieldX = odometry.getX() + camXr * cos - camYr * sin;
            double lensFieldY = odometry.getY() + camXr * sin + camYr * cos;

            double bearingFromLens = Ballistics.wrapRad(
                    Math.atan2(hiveTracker.getTargetFieldY() - lensFieldY,
                               hiveTracker.getTargetFieldX() - lensFieldX) - heading);

            // HONEST LIMIT: the stored field estimate was itself built using a turret angle, so
            // this bounds the drift rather than establishing truth. It converges while the initial
            // zero is roughly right and the HIVE is in view; it cannot recover a turret that is
            // already lost. Only a sensor does that -- see Turret.USE_POSITION_SERVOS.
            turret.correctAngleFromVision(
                    Ballistics.wrapRad(bearingFromLens - bearing
                            - Math.toRadians(RobotConstants.Camera.YAW_DEG)),
                    RobotConstants.Turret.VISION_CORRECT_ALPHA);
        }

        // ---- FLIP: the HIVE went past a limit -> spin the other way round to it ------------
        if (manualTurretPower != 0) {
            flipping = false;
        } else {
            double want = turret.getDesiredAngleRad();
            if (flipping) {
                runFlip(want);
            } else if (want > Turret.softHi() + RobotConstants.Turret.FLIP_TRIGGER_RAD
                    || want < Turret.softLo() - RobotConstants.Turret.FLIP_TRIGGER_RAD) {
                startFlip(want);
            }
        }

        driveTurret();
    }

    // ==============================================================================================
    // Flip and search
    // ==============================================================================================

    private boolean flipping;
    private int flipDir;
    private double flipGoalRad;
    private boolean searchFull;
    private int searchReversals;

    /**
     * The target is past a limit: go the OTHER way round. Turret travel is more than a full turn,
     * so the same direction always exists on the far side; aim for it.
     */
    private void startFlip(double wantRad) {
        flipDir = wantRad > Turret.softHi() ? -1 : +1;
        double goal = turret.repInsideToward(wantRad, flipDir);
        flipGoalRad = Double.isNaN(goal) ? (flipDir > 0 ? Turret.softHi() : Turret.softLo()) : goal;
        flipping = true;
    }

    /**
     * One loop of a flip. Ends when it arrives, or EARLIER the moment the camera sees our HIVE
     * somewhere the turret can reach from where it is (it found the tag on the way: lock on).
     *
     * @param wantRad where the target is, robot frame (NaN = not known right now)
     */
    private void runFlip(double wantRad) {
        double here = turret.getAngleRad();
        if (!Double.isNaN(wantRad)) {
            boolean reachableHere = wantRad >= Turret.softLo() && wantRad <= Turret.softHi()
                    && Math.abs(wantRad - here) < Math.toRadians(60);
            if (turret.isVisionFresh() && reachableHere) {
                flipping = false;           // found it on the way: normal tracking takes over
                return;
            }
            double g = turret.repInsideToward(wantRad, flipDir);
            if (!Double.isNaN(g)) flipGoalRad = g;   // the robot may still be turning
        }
        double left = flipGoalRad - here;
        if (Math.signum(left) != flipDir || Math.abs(left) < RobotConstants.Turret.FLIP_DONE_RAD) {
            flipping = false;               // arrived
            searchCentreRad = here;
            return;
        }
        turret.commandScanRate(flipDir * RobotConstants.Turret.FLIP_RATE_RAD_S,
                RobotConstants.Turret.FLIP_MAX_POWER);
    }

    /**
     * Search for the HIVE. First a short sweep around where it was last seen. If that finds
     * nothing -- or the sweep hits a limit -- sweep the WHOLE travel, limit to limit: at each
     * limit turn round and go all the way to the other one. Any sighting ends the search.
     */
    private void search() {
        double here = turret.getAngleRad();
        double limLo = Turret.softLo() + Math.toRadians(3);
        double limHi = Turret.softHi() - Math.toRadians(3);
        double lo, hi, rate, cap;
        if (searchFull) {
            lo = limLo;
            hi = limHi;
            rate = RobotConstants.Turret.FULL_SCAN_RATE_RAD_S;
            cap = RobotConstants.Turret.MAX_POWER;
        } else {
            lo = Math.max(searchCentreRad - RobotConstants.Turret.SEARCH_ARC_RAD, limLo);
            hi = Math.min(searchCentreRad + RobotConstants.Turret.SEARCH_ARC_RAD, limHi);
            rate = RobotConstants.Turret.SCAN_RATE_RAD_S;
            cap = RobotConstants.Turret.MAX_POWER;
        }
        if (here >= hi && searchDir > 0) {
            searchDir = -1;
            edgeReached(hi >= limHi - 1e-6);
        } else if (here <= lo && searchDir < 0) {
            searchDir = +1;
            edgeReached(lo <= limLo + 1e-6);
        }
        turret.commandScanRate(searchDir * rate, cap);
    }

    private void edgeReached(boolean atLimit) {
        searchReversals++;
        if (atLimit || searchReversals >= 2) searchFull = true;   // go limit to limit from now on
    }

    /** True while spinning the long way round to the far side. */
    public boolean isFlipping() { return flipping; }

    /** True once the search has widened to full limit-to-limit sweeps. */
    public boolean isSearchingFull() { return searching && searchFull; }

    /** Automatic turret control, unless the operator is steering it by hand. */
    private void driveTurret() {
        if (manualTurretPower == 0) {
            turret.update(odometry.getHeadingVelRad());
            return;
        }
        double p = manualTurretPower;
        double a = turret.getAngleRad();
        double margin = RobotConstants.Turret.LIMIT_MARGIN_RAD;
        if (a >= RobotConstants.Turret.MAX_ANGLE_RAD - margin && p > 0) p = 0;
        if (a <= RobotConstants.Turret.MIN_ANGLE_RAD + margin && p < 0) p = 0;
        turret.setRawPower(p);
    }

    /**
     * Steer the turret by hand: power -1..1, + = left (CCW). 0 hands it back to auto-aim, which
     * picks up from wherever it was left. Soft limits still apply.
     */
    public void setManualTurretPower(double power) { manualTurretPower = power; }

    public boolean isTurretManual() { return manualTurretPower != 0; }

    /** Shoot-on-the-move lead on/off, to compare. On is the match setting. */
    public void setLeadEnabled(boolean enabled) { leadEnabled = enabled; }

    public boolean isLeadEnabled() { return leadEnabled; }

    /** Operator aim trim, radians, + = left. */
    public void setAimTrimRad(double trimRad) { aimTrimRad = trimRad; }

    public double getAimTrimRad() { return aimTrimRad; }

    private double offsetRad;

    /** The table offset (AimOffsetTable) used this loop, degrees. Not including the live trim. */
    public double getTableOffsetDeg() { return Math.toDegrees(offsetRad); }

    /** Flywheel speed to hold before the HIVE has been seen. 0 = stay stopped until then. */
    public void setPreSpinRpm(double rpm) { preSpinRpm = rpm; }

    /**
     * Everything that must be true before a ball is released.
     *
     * <p>{@code hasFirableTarget()} is the gate that decides whether a remembered target is still
     * good enough to shoot at: LIVE always is, MEMORY is while the odometry drift accumulated
     * since the last sighting is inside the range-dependent budget, and MEMORY_STALE is not. That
     * replaced a bare 1.5-second clock, which for a target that does not move was measuring the
     * wrong thing entirely.
     *
     * <p>If the drivers report that it has stopped firing, the gates to look at first are this one
     * and {@code turret.isOnTarget()} -- the aim band was tightened to 1 degree on 2026-12-11.
     */
    public boolean isReadyToFire() {
        return aimingEnabled
                && flywheelEnabled
                && !flipping
                && !turret.isStalled()
                && assumedBall.canFire()
                && solution.valid
                && turret.isOnTarget()
                && shooter.isAtSpeed()
                && hiveTracker.hasFirableTarget();
    }

    /**
     * The aim half of {@link #isReadyToFire()}: target known, shot possible, turret on it. The
     * Feeder checks this BETWEEN balls of a volley (Feeder.setAimGate), so if the robot turns or
     * swerves mid-volley the next ball waits for the turret instead of flying off.
     */
    public boolean isAimedForShot() {
        return aimingEnabled && !flipping && !turret.isStalled()
                && hiveTracker.hasFirableTarget() && solution.valid
                && turret.isOnTarget();
    }

    /** One short line explaining what is blocking the shot, for the driver's telemetry. */
    public String getReadinessText() {
        if (!aimingEnabled) return "AIM OFF";
        if (!flywheelEnabled) return "SHOOTER OFF (GP2 touchpad turns it on)";
        if (flipping) return "TURRET FLIPPING round to the other side";
        String turretFault = turret.getFaultText();
        if (turretFault != null) return turretFault;
        // An unidentified ball has no valid RPM, so firing it is a guaranteed miss that will get
        // blamed on the ballistics rather than on the color sensor.
        if (!assumedBall.canFire()) return "BALL NOT IDENTIFIED -- will not fire";
        if (!hiveTracker.hasAimPoint()) return "NO TARGET";
        if (!hiveTracker.hasFirableTarget()) {
            return String.format("MEMORY DRIFTED %.1f in -- aiming only, drive closer",
                    hiveTracker.getDriftLateralIn());
        }
        if (!solution.valid) return "NO SOLUTION: " + solution.failReason;
        if (!turret.isOnTarget()) return String.format("TURRET %+.1f deg", turret.getErrorDeg());
        if (!shooter.isAtSpeed()) {
            // Say WHY it is not at speed when the shooter knows. "SPINNING" forever and "jammed"
            // or "the second flywheel is wired backwards" look identical otherwise, and in an
            // autonomous the difference is a lost match versus a two-minute fix.
            String fault = shooter.getFaultText();
            if (fault != null) return fault;
            return String.format("SPINNING %+.0f rpm", shooter.getRpmError());
        }
        return "READY";
    }

    /**
     * Where to centre the search sweep, radians in the ROBOT frame. Set this to the open-loop
     * pre-aim at init so the first search starts near where the HIVE should be rather than at
     * turret zero.
     */
    public void setSearchCentreRad(double angleRad) { searchCentreRad = angleRad; }

    /** Turn the search sweep off, e.g. while bench-testing the turret by hand. */
    public void setSearchEnabled(boolean enabled) { searchEnabled = enabled; }

    /** True while sweeping to look for the HIVE rather than tracking it. */
    public boolean isSearching() { return searching; }

    public Ballistics.Solution getSolution() { return solution; }

    public BallType getAssumedBall() { return assumedBall; }

    /** Override the ball type, e.g. while tuning with a hopper the sensor cannot see into. */
    public void setAssumedBall(BallType type) { assumedBall = type; }
}
