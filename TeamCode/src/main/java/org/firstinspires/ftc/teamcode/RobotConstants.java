package org.firstinspires.ftc.teamcode;

/**
 * Every number you will ever need to tune lives in this one file.
 *
 * <h2>Coordinate conventions used by ALL of our code</h2>
 * We deliberately use the same convention the FTC SDK and the goBILDA Pinpoint use, so that
 * nothing ever needs a sign flip:
 * <ul>
 *   <li><b>+X is forward</b></li>
 *   <li><b>+Y is to the left</b> (strafe left)</li>
 *   <li><b>+heading is counter-clockwise</b>, 0 rad means "pointing along +X"</li>
 *   <li><b>+Z is up</b></li>
 * </ul>
 * AprilTag {@code ftcPose.bearing} follows the same rule: positive bearing means the target is
 * to our LEFT. (Confirmed from the SDK sample RobotAutoDriveToAprilTagOmni, which feeds bearing
 * straight into a counter-clockwise turn.)
 *
 * <h2>Units</h2>
 * <b>Inches</b> and <b>radians</b> internally. Telemetry converts to degrees for humans.
 * The Pinpoint natively speaks millimetres, so {@link org.firstinspires.ftc.teamcode.subsystems.Odometry}
 * asks it for inches explicitly on every call.
 *
 * <p>Anything marked {@code TUNE ME} is a placeholder. The code will run with these values but the
 * robot will not be accurate until you measure them. Each one says which OpMode measures it.
 */
public final class RobotConstants {

    private RobotConstants() {}

    // ==========================================================================================
    // 1. HARDWARE CONFIGURATION NAMES
    //    These strings must match EXACTLY what you type into the Robot Configuration on the
    //    Driver Station. Lowercase with underscores is the convention.
    // ==========================================================================================
    public static final class Names {
        // -- Drivetrain: Control Hub motor ports 0-3 --
        // These match the team's EXISTING Robot Configuration exactly (lowercase, no separators).
        // The physical configuration wins over any naming convention -- renaming devices on the
        // Driver Station to match a style guide is a great way to break working code the night
        // before a competition.
        public static final String FRONT_LEFT   = "leftfront";
        public static final String FRONT_RIGHT  = "rightfront";
        public static final String BACK_LEFT    = "leftback";
        public static final String BACK_RIGHT   = "rightback";
        /** Kicker servo: pushes balls into the flywheel. goBILDA Dual Mode 300-deg torque servo, POSITION mode. */
        public static final String KICKER        = "kicker";

        /** Turret: two continuous goBILDA Dual Mode Speed servos, Expansion Hub servo 4 and 5. */
        public static final String TURRET_1      = "turret1";
        public static final String TURRET_2      = "turret2";

        /**
         * The goBILDA Pinpoint, as it is ACTUALLY named in the team's robot configuration.
         *
         * <p><b>It is "odomcomp", not "pinpoint".</b> Read straight out of the Hub's own
         * {@code /sdcard/FIRST/firstconfig.xml}:
         * <pre>&lt;goBILDAPinpoint name="odomcomp" port="0" bus="1" /&gt;</pre>
         * An earlier version of this file guessed "pinpoint", which would have thrown at init in
         * every odometry OpMode with a message saying the device was missing -- sending you to look
         * at the I2C cable instead of at a string.
         *
         * <p>Good news from the same file: it is already on <b>bus 1</b>, which is correct. Bus 0 is
         * taken by {@code ControlHubImuBHI260AP name="imu"} -- the Control Hub's built-in IMU -- which
         * is exactly why the Pinpoint must not go there.
         */
        public static final String PINPOINT      = "odomcomp";

        // -- Shooter / turret --
        /**
         * All lowercase, on <b>Control Hub motor port 3</b>.
         *
         * <p>This has now been both spellings: the team's original OnBot code used "Flywheel" on the
         * Expansion Hub, and after the rewire it is "flywheel" on the Control Hub.
         * {@code hardwareMap.get} is <b>case-sensitive</b>, and a mismatch throws at init with a
         * message that only says the device is missing -- which sends you to the wiring rather than
         * to the spelling. If the shooter ever dies at INIT, check this against the Robot
         * Configuration before anything else.
         *
         * <p>Being on the Control Hub rather than the Expansion Hub is a small win: its reads do not
         * travel over RS485, so there is slightly less latency in the velocity feedback.
         */
        public static final String FLYWHEEL      = "Flywheel";
        public static final String FLYWHEEL_2    = "flywheel_2";   // set USE_DUAL_FLYWHEEL=false if absent
        public static final String TURRET        = "turret";       // not configured yet
        public static final String FEEDER        = "transfer";

        // -- Intake / sorting -- (existing config names)
        public static final String INTAKE        = "intakemain";
        public static final String BALL_COLOR    = "ball_color";   // REV Color Sensor V3 in the hopper throat

        // -- Vision --
        /** Turret/AprilTag camera. Points at the HIVE. */
        public static final String WEBCAM        = "Webcam 1";
        /**
         * Intake/ball camera. Points down and forward at the floor.
         *
         * <p>Two cameras is the right answer here rather than a shortcut: the tag camera must look
         * up at the HIVE while the ball camera looks down at the floor, so one camera physically
         * cannot do both. If you only have one for now, see {@link org.firstinspires.ftc.teamcode.vision.BallTracker}
         * for the single-camera arrangement.
         */
        public static final String WEBCAM_BALLS  = "Webcam 2";

        /**
         * Limelight 3A. It is not added from the device-type dropdown -- run a <b>scan</b> in the
         * Robot Configuration and it appears as <b>"Ethernet Device"</b>, which you rename to this.
         *
         * <p>Wiring: one USB-C to USB-A cable into the Control Hub's <b>USB 3.0 (blue) Type-A</b>
         * host port. No separate power -- it is bus-powered at 4 W. The USB-C port on the Hub is a
         * <i>device</i> port for a PC and cannot host it. A Control Hub supports only ONE Limelight,
         * and if you add a webcam it goes on the remaining USB 2.0 port.
         *
         * <p>Watch out for the two different IP addresses: the small grey text under the device name
         * in the config is the <b>Control Hub's</b> DHCP-assigned address, not the Limelight's. The
         * IP field in the config wants the Limelight's own, which defaults to the same subnet with
         * last octet 1. Confusing these is the classic setup failure.
         */
        public static final String LIMELIGHT     = "limelight";

        /** Flower intake: torque servo (POSITION mode) on Control Hub servo port 0. */
        public static final String FLOWER        = "flower";
    }

    // ==========================================================================================
    // 1b. FLOWER INTAKE  (torque servo "flower", Control Hub servo port 0)
    //     Positions are servo positions 0..1. Find them with T24 Flower Intake Test and copy
    //     the "paste" lines from its screen into here.
    // ==========================================================================================
    public static final class Flower {
        // 2026-12-13: from T24 on the robot (WIDE range, FORWARD).
        /** Folded up / out of the way. (78 deg) */
        public static double STOW_POS     = 0.260;
        /** Down, picking balls up off the floor. (189 deg) */
        public static double INTAKE_POS   = 0.630;
        /** Holding balls / handing them to the transfer. (150 deg) */
        public static double HOLD_POS     = 0.500;
        /** A spare spot to try something else. (69 deg) */
        public static double EXTRA_POS    = 0.230;
        /** true = use the servo's full 500-2500 us pulse (about 300 deg on a goBILDA torque servo). */
        public static boolean WIDE_RANGE  = true;
        /** Flip the servo's direction. */
        public static boolean REVERSED    = false;

        /**
         * Seconds for one full rock of the flower while sweeping (T24, R3).
         *
         * <p>A PERIOD in seconds, not an angular frequency. 1.2 s is about as fast as a torque
         * servo will follow a full-range rock without the commanded position running away from
         * where the horn actually is.
         */
        public static double SWEEP_PERIOD_SEC = 1.2;
        /** How fast the servo moves between spots, in degrees per second. 0 = as fast as it can. */
        public static double MOVE_DEG_PER_SEC = 0;

        // Used only when "flower" is configured as a Continuous Rotation servo (it spins).
        public static double FAST_POWER     = 1.0;
        public static double MEDIUM_POWER   = 0.6;
        public static double SLOW_POWER     = 0.3;
        public static double BACKWARD_POWER = -0.6;
    }

    // ==========================================================================================
    // 2. ODOMETRY  (goBILDA 4-Bar Odometry Pack: 2 pods + Pinpoint computer)
    // ==========================================================================================
    public static final class Odo {
        /**
         * Distance from the robot's tracking point to each pod, in MILLIMETRES.
         * The Pinpoint wants mm, so we keep these in mm to avoid a conversion mistake.
         *
         * <p>X_POD_OFFSET: how far SIDEWAYS the X (forward-facing) pod sits.
         *    Left of the tracking point is POSITIVE, right is NEGATIVE.
         * <p>Y_POD_OFFSET: how far FORWARD the Y (sideways-facing) pod sits.
         *    Forward of the tracking point is POSITIVE, backward is NEGATIVE.
         *
         * <p>The "tracking point" is whatever point on the robot you want the reported pose to
         * describe. Use the centre of rotation of the drivetrain -- for a square mecanum chassis
         * that is the geometric centre.
         *
         * <p>TUNE ME: measure with a ruler first, then refine with {@code T2_PinpointOffsetTuner}.
         */
        public static final double X_POD_OFFSET_MM = 82.9;
        public static final double Y_POD_OFFSET_MM = 3.0;
        /**
         * Which way each pod counts. The X pod must count UP when the robot is pushed FORWARD.
         * The Y pod must count UP when the robot is pushed to the LEFT.
         * TUNE ME: {@code T1_OdometryTest} tells you if either is backwards.
         */
        public static final boolean REVERSE_X_ENCODER = false;
        public static final boolean REVERSE_Y_ENCODER = false;

        /**
         * Does the Pinpoint report velocity in the FIELD frame or the ROBOT frame?
         *
         * <p>This matters enormously for shooting on the move, and goBILDA's own docs are
         * ambiguous (they label position "X (forward)" even though position is clearly a field
         * coordinate). Rather than guess, run {@code T3_VelocityFrameTest} -- it answers the
         * question on your actual robot in about 20 seconds -- and set this flag to match.
         *
         * <p>If true, {@link org.firstinspires.ftc.teamcode.subsystems.Odometry} rotates the
         * velocity by the current heading to produce field velocity.
         *
         * <p><b>Now set to false, on third-party evidence.</b> Pedro Pathing's own
         * {@code PinpointLocalizer} feeds the Pinpoint's {@code getVelX()}/{@code getVelY()}
         * straight into its <i>field-frame</i> velocity slot with no rotation applied. Pedro is a
         * widely used, actively maintained library whose path following would visibly break if that
         * were wrong, so it is strong evidence the Pinpoint reports field-relative velocity.
         *
         * <p>Still run {@code T3_VelocityFrameTest} to confirm it on your robot. Third-party
         * evidence is not the same as a measurement, this is load-bearing for the turret, and the
         * test takes twenty seconds.
         */
        public static final boolean VELOCITY_IS_ROBOT_RELATIVE = false;

        /**
         * How long we keep pose history, for matching a camera frame to the pose at the moment
         * the shutter opened. 0.5 s is plenty -- webcam latency is typically 30-100 ms.
         */
        public static final double POSE_HISTORY_SECONDS = 0.5;
    }

    // ==========================================================================================
    // 3. DRIVETRAIN
    // ==========================================================================================
    public static final class Drive {
        /**
         * Flip these if a wheel spins the wrong way.
         *
         * <p><b>All four were inverted after the 2026-10-11 rewire</b> -- pushing the stick forward
         * drove the robot backward, cleanly, with no veer. A clean whole-robot inversion like that
         * means every motor is backwards, not just one side, so all four flags flipped together.
         *
         * <p>Worth understanding why that single change fixes three symptoms at once: with every
         * wheel reversed, the robot's response to forward, strafe <i>and</i> rotation are all
         * inverted together. So if forward was backward, strafe and rotation were backward too --
         * and flipping all four corrects all three in one go. (This is also why "reversed on the
         * wrong side" can never explain a rotation-only fault.)
         *
         * <p>If instead ONE wheel is wrong, the robot veers or spins rather than cleanly reversing.
         * In that case flip only that corner.
         */
        public static final boolean REVERSE_FRONT_LEFT  = true;
        public static final boolean REVERSE_BACK_LEFT   = true;
        public static final boolean REVERSE_FRONT_RIGHT = false;
        public static final boolean REVERSE_BACK_RIGHT  = false;

        /** Deadband on the joysticks, to stop drift from a worn gamepad. */
        // 2026-12-11: 0.05 -> 0.08, and this is a PREREQUISITE for the heading hold below, not a
        // separate nicety. The hold only owns the yaw axis while the turn stick reads exactly
        // zero; a controller resting at 0.06 therefore DISARMS the hold permanently and the robot
        // keeps veering with a hold that looks enabled. 0.05 is also the odd one out in this repo
        // -- the gunner's manual turret deadbands at 0.15 and the turret tests at 0.10.
        //
        // shapeStick RESCALES, so nothing is lost: output still starts at 0 right at the edge and
        // still reaches 1 at full stick. Run T21 and read the resting stick values; if either pad
        // rests above 0.08, raise this rather than wondering why the hold never engages.
        public static final double STICK_DEADBAND = 0.08;

        /**
         * SLOW MODE speed, 0..1 (0.55 = 55% of full speed). Not final: the driver changes it
         * live with GP1 d-pad up/down in the APEX TeleOp. Put the number you like here.
         */
        public static double SLOW_MODE_SCALE = 0.55;

        /**
         * Stick feel. 1.0 = linear (half stick = half speed, feels most "instant"), 2.0 = squared
         * (half stick = quarter speed: fine control, but small pushes feel slow to respond).
         * 1.5 is in between. Was 2.0 everywhere until 2026-12-09.
         */
        public static double STICK_CURVE = 1.5;

        /** P gain for the "snap to heading" helper, in power per radian of error. TUNE ME. */
        // These two belong to driveFieldCentricWithHeadingLock, a POINT-TURN-TO-HEADING helper
        // with no call sites anywhere in the repo. They are NOT the heading-hold gains: a hold
        // needs a lower gain plus a rate term, a point turn needs a higher gain plus a static
        // feedforward, and one pair of numbers cannot be both. The hold uses HOLD_* below.
        public static final double HEADING_LOCK_KP = 1.2;
        public static final double HEADING_LOCK_MAX = 0.5;

        // ---- HEADING HOLD -------------------------------------------------------------------
        //
        // Why the robot does not drive straight: the yaw axis is fully open loop. Four
        // independent setPower calls in RUN_WITHOUT_ENCODER, so motor-to-motor variation, unequal
        // wheel preload and -- on this robot specifically -- the left half of the drivetrain
        // living on the Expansion Hub while the right half is on the Control Hub all push the
        // heading around with nothing watching. setPower is a duty cycle, not a voltage, so the
        // two sides see different motor volts under load.
        //
        // The mixing matrix and the four REVERSE_* flags are NOT the problem; they are byte-for-
        // byte the SDK's own reference and self-consistent with +X forward / +Y left / +yaw CCW.
        // Do not go looking for a sign error -- and in particular do not flip a REVERSE_* flag,
        // because pedro/PedroConstants.java reads the same four booleans, so chasing a TeleOp
        // veer that way silently re-signs the 30-second autonomous too.
        //
        // The fix is to close the loop on the Pinpoint whenever the driver is not turning.

        /** Proportional gain, yaw units per radian of heading error. */
        public static double HOLD_KP = 0.60;

        /**
         * Rate term. Usable here, unlike on the turret, because the Pinpoint reports a MEASURED
         * heading rate rather than a differentiated position -- there is no staircase to amplify.
         */
        public static double HOLD_KD = 0.10;

        /** Integral, to absorb the steady asymmetry that causes the veer in the first place. */
        public static double HOLD_KI = 0.60;

        /** Integral clamp. Small: it only has to cancel a few percent of drivetrain mismatch. */
        public static double HOLD_I_MAX = 0.06;

        /**
         * Total authority of the hold. <b>0.10, not 0.25, and the reason is the turret.</b>
         *
         * <p>The turret cancels chassis rotation through {@code rate += -headingVelRad}, and its
         * whole budget is about 78 deg/s of which the aim term may already claim 60. A hold
         * clamped at 0.25 can inject up to 63 deg/s of yaw the driver never asked for -- more
         * than the turret has left -- and the turret clips the SUM, so what gets sacrificed is the
         * aim correction. Every hold transient would then either block a volley (isReadyToFire
         * needs the turret inside 1 deg) or spoil one.
         *
         * <p>0.10 is 25 deg/s: still 4x the worst veer it has to reject and 4x the steady-state
         * correction it needs, so it loses nothing it is actually for.
         */
        public static double HOLD_MAX = 0.10;

        /**
         * Rate damping applied after the driver releases mid-turn, before the hold latches.
         *
         * <p><b>Zero on purpose.</b> That branch fires at exactly the moment the driver lets go
         * so the gunner can shoot, so any yaw it adds lands on the turret during the shot. The
         * motors are already in BRAKE, which decays the spin on its own; the hold simply waits for
         * {@link #HOLD_CAPTURE_RATE_RAD_S} and latches wherever the robot actually stopped.
         */
        public static double HOLD_BRAKE_KD = 0.0;

        /**
         * The hold latches once the measured yaw rate falls below this, NOT at the instant the
         * stick is released. Latching on release would capture the heading mid-spin and then
         * snap the robot back to it -- the classic heading-hold complaint.
         */
        public static final double HOLD_CAPTURE_RATE_RAD_S = Math.toRadians(25);

        /**
         * Past this much error the hold gives up and adopts the current heading.
         *
         * <p>This is the "shoved by another robot" case. Without it the robot pushes back at full
         * authority for as long as the contact lasts and then spins back when the opponent moves
         * away -- which is worse than not holding at all.
         */
        public static final double HOLD_BAIL_RAD = Math.toRadians(30);

        /** Keep holding this long after the driver stops translating, then release. */
        public static final double HOLD_GRACE_SEC = 0.25;

        // ---- Drivetrain geometry, from the actual hardware ----------------------------------
        // 4x goBILDA 5203-2402-0019 (19.2:1, 312 RPM) on goBILDA 104 mm mecanum wheels.

        /** Encoder counts per revolution of a drive wheel. goBILDA's published figure for 19.2:1. */
        public static final double TICKS_PER_REV = 537.7;

        /**
         * Wheel diameter, inches. <b>104 mm is 4.094488 in, not 4.0.</b> Using 4.0 makes every
         * distance read 2.4% short, which is exactly the kind of error that looks like bad tuning.
         *
         * <p>Expect the effective rolling diameter under a loaded robot to be 1-3 mm UNDER nominal
         * with soft rollers, so verify against a measured 120 in push test rather than trusting
         * the nominal number.
         */
        public static final double WHEEL_DIAMETER_IN = 4.094488;

        public static final double WHEEL_CIRCUMFERENCE_IN = Math.PI * WHEEL_DIAMETER_IN; // 12.863
        public static final double TICKS_PER_INCH = TICKS_PER_REV / WHEEL_CIRCUMFERENCE_IN; // 41.80
        public static final double INCHES_PER_TICK = WHEEL_CIRCUMFERENCE_IN / TICKS_PER_REV; // 0.02392

        /**
         * Theoretical free speed, in/s, at 312 RPM. <b>An upper bound and a sanity check only</b> --
         * a real robot reaches roughly 80-85% of it. Expect to measure 53-58 in/s forward and
         * 42-46 in/s strafing. Pedro Pathing's translational constants must be MEASURED by its
         * tuners, never computed from this.
         */
        public static final double FREE_SPEED_IN_PER_SEC = 66.889;
    }

    // ==========================================================================================
    // 4. SHOOTER GEOMETRY AND BALLISTICS
    // ==========================================================================================
    public static final class Shoot {
        /**
         * Where the ball actually leaves the robot, relative to the odometry tracking point,
         * in INCHES, in the robot frame (+X forward, +Y left, +Z up from the floor).
         * Measure to the point where the ball loses contact with the flywheel.
         * TUNE ME (tape measure).
         */
        public static final double MUZZLE_X_IN = 2.0;
        public static final double MUZZLE_Y_IN = 0.0;
        public static final double MUZZLE_Z_IN = 14.0;

        /**
         * Fixed launch angle of the hood, <b>above horizontal</b>, in DEGREES.
         *
         * <p><b>78 degrees -- this is an UNDERHAND shooter and the angle is extreme.</b> Verify the
         * reference direction before trusting any shot: 78 above horizontal is nearly vertical,
         * whereas 78 from vertical would be 12 above horizontal, and those behave completely
         * differently. If shots fly absurdly high or absurdly flat, this is the first number to
         * check.
         *
         * <h3>What 78 degrees buys and costs</h3>
         * For a 100 in shot from a 14 in muzzle to a 36 in CELL:
         * <table>
         *   <tr><th>Hood</th><th>Flight</th><th>Exit</th><th>RPM</th><th>Apex</th><th>Lead @40 in/s</th><th>in/RPM</th></tr>
         *   <tr><td>40</td><td>0.57 s</td><td>231 in/s</td><td>2200</td><td>3.5 ft</td><td>23 in</td><td>0.123</td></tr>
         *   <tr><td>55</td><td>0.79 s</td><td>220 in/s</td><td>2100</td><td>4.7 ft</td><td>32 in</td><td>0.112</td></tr>
         *   <tr><td>78</td><td><b>1.52 s</b></td><td>316 in/s</td><td>3010</td><td><b>11.4 ft</b></td><td><b>61 in</b></td><td>0.070</td></tr>
         * </table>
         *
         * <h3>THE BIGGER PROBLEM: the CELL opening is not an upward funnel</h3>
         * Competition Manual section 9 settles this. The opening is a <b>pentagon 20 in wide by
         * 14 in tall and 12.04 in deep</b>, and its plane is <b>tilted 59.8 deg from horizontal</b>
         * -- it faces OUTWARD with its normal 30 deg above horizontal. It behaves like a
         * backward-leaning catch slot, not a hole in a table.
         *
         * <p>So a ball should arrive <b>descending at about 30 degrees</b>, travelling inward, to
         * pass straight down the 12 in tube. At a 78 degree hood the ball arrives descending at
         * <b>75 degrees</b> -- 45 degrees off the tube axis. Crossing 12.04 in of depth at that
         * angle drifts it further sideways than the aperture is tall, so it <b>clips the inside of
         * the tube</b> instead of entering.
         *
         * <p>The hood that puts the ball on the tube axis is roughly <b>64 deg at 60 in, 56 deg at
         * 100 in, 50 deg at 150 in</b> -- so 50-60 degrees covers the useful range. That is the same
         * answer the flight-time argument gives, arrived at independently, which is a good sign.
         *
         * <p><b>Good:</b> range is roughly half as sensitive to RPM error as a 40 degree hood
         * (0.070 vs 0.123 in/RPM). For a stationary shot into a horizontal hoop this would be
         * excellent -- but this target is not a horizontal hoop.
         *
         * <p><b>Bad, and it works against shooting on the move:</b> flight time is 1.52 s. The
         * solver in {@link org.firstinspires.ftc.teamcode.util.Ballistics} assumes robot velocity
         * stays constant for the whole flight, and 1.5 s is long enough on a path that the robot has
         * probably begun a turn. The lead is 61 in at only 40 in/s, so a 10% velocity error becomes
         * a 6 in miss where a 40 degree hood would give 2.3 in -- velocity error hurts about 2.7x
         * more. At 150 in the apex reaches 16.3 ft, which is worth checking against your venue
         * ceiling.
         *
         * <p>Practical consequence: with this hood, prefer decelerating briefly into the shot over
         * firing at full speed. Around 55-60 degrees would keep most of the entry forgiveness while
         * roughly halving both flight time and lead.
         */
        // 2026-12-11: THE HOOD WAS REBUILT AT 62 DEGREES (team, measured). Was 78.
        //
        // Why it mattered, in one line: at 78 deg a 100 in shot needed 3027 rpm and the motors
        // measure out at 2919, so the far half of the field was not reachable at all -- and the
        // ball arrived 77 deg below horizontal into a 12 in slot whose tube axis is 30 deg, so
        // it clipped the inside rather than entering.
        //
        // At 62 deg (aim height ~40 in, muzzle 14 in, efficiency 0.50):
        //    floor   rpm   arrival        floor   rpm   arrival
        //     40 in  1611    30 deg        90 in  2125    52 deg
        //     60 in  1820    45 deg       110 in  2311    55 deg
        //     70 in  1925    49 deg       120 in  2400    55 deg   <- usable limit
        //     80 in  2027    51 deg       140 in  2568    56 deg   <- no recovery headroom
        //
        // Usable range went from about 70 in to about 120 in, mid-field rpm dropped ~580, and the
        // recovery authority at mid-field went from 287 rpm to 1071 (see the KV/KP note below).
        // 30 deg of arrival -- dead on the CELL's tube axis -- now happens at 40 in of floor
        // distance instead of nowhere.
        public static final double LAUNCH_PITCH_DEG = 62.0;

        /** Flywheel outside diameter in inches, INCLUDING any compliant wheel tread. TUNE ME. */
        public static final double FLYWHEEL_DIAMETER_IN = 4.0;

        /**
         * FALSE: this team has exactly ONE shooter motor (goBILDA 5203-2402-0001, 1:1, 6000 RPM).
         *
         * <p>Leaving this true throws {@code IllegalArgumentException} out of Shooter's constructor
         * at OpMode <b>init</b> -- the OpMode dies before START, which reads like a config problem
         * rather than a constants problem.
         */
        public static final boolean USE_DUAL_FLYWHEEL = true;

        /**
         * Which way the flywheel spins. Flip this if the ball is thrown the wrong way.
         *
         * <p>Nothing was setting a direction on the flywheel before, so it ran whichever way the
         * motor happened to be wired -- and on this robot that was backwards.
         *
         * <p>Change it <b>here</b>, not by flipping signs at call sites. The shooter is commanded by
         * RPM and {@link #MAX_FLYWHEEL_RPM} clamps at 0 on the low end, so a negative "fix" applied
         * somewhere else would clamp straight back to zero and look like a dead motor.
         *
         * <p>If you add a second flywheel later, it is driven to the OPPOSITE direction
         * automatically -- opposed wheels have to counter-rotate to throw the ball forward.
         */
        public static final boolean REVERSE_FLYWHEEL = true;

        /**
         * Direction of the second flywheel motor (flywheel_2). Both motors turn the SAME shaft,
         * so this depends only on how flywheel_2 is mounted. Found with T13 Stage 1; if wrong,
         * the two motors fight each other.
         */
        public static final boolean REVERSE_FLYWHEEL_2 = false;

        /**
         * Encoder counts per revolution of the flywheel. <b>28.0 is correct as written</b> for this
         * team's motor.
         *
         * <p>Every goBILDA Yellow Jacket puts its encoder on the <b>bare motor shaft, before the
         * gearbox</b>, at 28 counts/rev. goBILDA's published "PPR at the Output Shaft" is just
         * {@code 28 x exact gear ratio}. The shooter is 1:1, so output PPR = 28. If you ever belt
         * the flywheel to a different speed, divide by the belt ratio.
         *
         * <p>A useful consequence: every 5203, whatever its gearbox, free-runs its encoder at about
         * <b>2800 ticks/sec</b>, because the motor shaft always turns at ~6000 RPM. The Control Hub
         * reports velocity in a signed 16-bit field (+/-32767 ticks/sec), so there is 11.7x
         * headroom -- closed-loop RPM control on a 6000 RPM motor is perfectly safe. The real
         * limitation is the opposite: 28 counts/rev is the <b>coarsest velocity feedback on the
         * robot</b>, which is why {@link #RPM_TOLERANCE} is generous and why D is useless here.
         */
        // Motor encoder: 28 ticks per MOTOR rev. Geared 2:1 DOWN (motor turns twice per flywheel
        // turn), so 56 ticks per FLYWHEEL rev. All RPM displays and targets are now FLYWHEEL RPM.
        public static final double FLYWHEEL_TICKS_PER_REV = 56.0;

        /**
         * Velocity PIDF for the flywheel.
         *
         * <p>F and P live on the same "32767 = full output" scale, so F is derived, not guessed:
         * {@code F = 32767 / maxTicksPerSecond = 32767 / 2800 = 11.70}. P belongs in the
         * {@code 0.1F .. F/3} band, so ~1.2 to ~3.9.
         *
         * <p>Leave <b>I at 0</b>: spin-up takes over a second on a real flywheel and any integral
         * term winds up hard and overshoots. Leave <b>D at 0</b>: at 28 counts/rev the velocity
         * signal is quantised coarsely enough that differentiating it produces noise, not damping.
         *
         * <p>Before overriding these at all, print {@code getPIDFCoefficients(RUN_USING_ENCODER)} --
         * the SDK ships tuned PIDF defaults for goBILDA motor types and they may beat these.
         */
        // ==========================================================================================
        //  !!  THESE FOUR REACH NO MATCH.  READ THIS BEFORE TUNING THEM.  !!
        //
        //  There are TWO flywheel controllers in this repo and only one of them runs in a match:
        //
        //    * The LIVE one is Shooter.java, used by APEX TeleOp, TeleOp Basic, TIP AUTO, T19,
        //      T22 and everything else that matters. It runs the motors in RUN_WITHOUT_ENCODER
        //      and closes the loop itself with KS / KV / KP below. It never reads these four.
        //
        //    * These four are read by EXACTLY ONE file: T7_IntakeTransferShooterTest, which puts
        //      the motor in RUN_USING_ENCODER and hands them to the SDK's own velocity PIDF.
        //      That is a different controller on a different scale with different units.
        //
        //  So tuning "the flywheel PID" in T7 changes nothing a match ever sees, and a number
        //  that looks good there will not transfer. TUNE KS / KV / KP, with T19 or T22.
        //
        //  Kept rather than deleted because T7 still works on its own terms, and because the
        //  derivation below is correct for the controller it belongs to.
        // ==========================================================================================
        public static final double FLYWHEEL_P = 1.17;   // T7 ONLY. 0.1 * F
        public static final double FLYWHEEL_I = 0.0;    // T7 ONLY
        public static final double FLYWHEEL_D = 0.0;    // T7 ONLY
        public static final double FLYWHEEL_F = 11.70;  // T7 ONLY. 32767 / 2800

        /**
         * Flywheel is "ready" when within this many RPM of target for READY_STABLE_SEC.
         *
         * <p>There is a genuine tension in this number and it is worth knowing about:
         * <ul>
         *   <li><b>Accuracy</b> wants it tight. Range changes about <b>0.117 in per RPM</b>, so
         *       40 RPM of error is ~4.7 in of range -- roughly half a CELL opening.</li>
         *   <li><b>Measurability</b> wants it loose. With only 28 counts/rev the Hub's velocity
         *       estimate is quantised in steps that can approach 100 RPM over a short sample
         *       window, so too tight a tolerance makes {@code isAtSpeed()} chatter or never latch
         *       at all -- and a gate that never closes is worse than a loose one.</li>
         * </ul>
         * 100 splits the difference. {@link org.firstinspires.ftc.teamcode.subsystems.Shooter}
         * averages several velocity samples to claw back some of the quantisation, which is what
         * makes a number this tight usable. Confirm on the real robot: if READY flickers, raise it.
         */
        // 60 / 0.15 s: the team's own numbers from ApexTeleOp and Shoot4Auto (2026-12-07).
        public static final double RPM_TOLERANCE = 60.0;
        public static final double READY_STABLE_SEC = 0.15;

        /**
         * The flywheel controller, copied from the team's working "Dual Flywheel FF+P Tuner"
         * (code-v1): {@code power = KV * rpm * (12 / volts) + KP * (target - smoothedRpm)}, the
         * same power to both motors. RPM_FILTER smooths the encoder: 0.6 keeps 60% of the old
         * reading each loop.
         */
        // ---- PIDF (2026-12-09, anish-experiment). Not final: T19 changes them live. ----------
        //
        //   power = (KS + KV * rpm) * (12 / battery volts)      <- F: feedforward, voltage-scaled
        //         +  KP * error                                 <- P: the team's 0.00030
        //         +  KI * (sum of error over time)              <- I: only within I_ZONE_RPM
        //
        // KV and KP are the team's tuned values (FlywheelPIDFTuner / ApexTeleOp / Shoot4Auto).
        // The voltage scaling is what keeps a sagging battery from slowing the wheel: at 11.5 V
        // the feedforward is automatically 4% bigger than at 12 V. KI cleans up whatever small
        // steady error is left (worn battery, warm motor) over about a second, and only near the
        // target, so it cannot wind up during spin-up or a shot's dip and cause overshoot.
        public static double KS = 0.0;
        public static double KV = 0.000373;
        public static double KP = 0.00030;
        public static double KI = 0.0;   // 2026-12-09: team wants EXACTLY ApexTeleOp: FF + P only
        public static double I_ZONE_RPM = 100;
        public static double I_MAX_POWER = 0.08;

        /** Kept for older tests. The Shooter now uses RPM_FILTER_TAU_SEC instead. */
        public static double RPM_FILTER = 0.6;   // per loop, exactly as ApexTeleOp (the Shooter uses this)

        /**
         * Speed smoothing as a TIME, seconds. The team's "0.6 per loop" was tuned in a short, fast
         * loop (~20 ms). The full robot's loop is slower, and a per-loop filter then lags much
         * more: the controller sees the speed late and overshoots. A time constant smooths the
         * same amount at any loop speed. 0.04 s = the team's 0.6 at a 20 ms loop.
         */
        public static double RPM_FILTER_TAU_SEC = 0.04;

        /**
         * RECOVERY BOOST: OFF since 2026-12-09. It pushed full power after each ball until the
         * wheel was ~110 rpm short and then let go, and with the speed reading lagging behind it
         * OVERSHOT -- the overshooting the team saw. Off = exactly the team's PIDF. The volley
         * still waits for the wheel to recover between balls (Feed.WAIT_FOR_RECOVERY).
         */
        public static boolean RECOVERY_BOOST = false;
        public static double KP_RECOVER = 0.0008;
        public static final double RECOVER_BAND_RPM = 40;

        /**
         * Measured shots: {distance inches, flywheel RPM} that SCORED, standing still. Filled in
         * with T18's TABLE page (Back -> TABLE). Empty = the physics guesses the RPM.
         * Example: {{45, 2150}, {62, 2300}, {80, 2450}}. Any order.
         */
        // DISTANCE = CAMERA LENS TO TAGS, straight line (tape measure, or the HIVE line on the
        // T18 screen). 2026-12-08 MEASURED by the team: 65.5 in needs 2450 rpm, "perfect".
        // With one point, other distances follow the physics curve scaled through it.
        // MEASURED ON THE ROBOT with T22, 2026-12-11: 66 in = 2317 rpm, 74 in = 2335 rpm.
        //
        // These replace the 65.5 = 2450 point, which had been taken against the OLD 78-degree
        // hood. Real shots beat any model, so the table wins wherever it has points -- that is
        // what a table is for.
        //
        // TWO CAVEATS BEFORE ANYONE EXTRAPOLATES FROM IT:
        //
        //   1. The two points are only 8 in apart and differ by 18 rpm, so the SLOPE they imply
        //      (2.2 rpm/in) is barely distinguishable from noise. The drag-corrected physics says
        //      about 17 rpm/in. A fit through two close points cannot settle that, so the curve
        //      outside 66-74 in is not yet trustworthy. Add points at roughly 40, 90 and 110 in.
        //
        //   2. They sit about 23% above what the physics predicts at the 62-degree hood, which
        //      most likely means the real transfer efficiency is nearer 0.41 than the no-slip
        //      ideal of 0.50 -- i.e. the ball slips on the wheel or the hood. That is ordinary for
        //      a flywheel shooter, and the table absorbs it near the measured points.
        public static final double[][] RPM_TABLE = {{66, 2317}, {74, 2335}};

        /**
         * Launch angle the RPM curve uses with fewer than 2 saved points. With 2+ points ShotTable
         * FITS the angle to them instead. This is a fitted "how the RPM grows with distance"
         * number, not the hood angle (LAUNCH_PITCH_DEG, still used for flight time and lead).
         */
        public static final double RPM_MODEL_PITCH_DEG = 78.0;

        /**
         * About how long from "the gate opens" to the ball leaving the wheel, seconds. While
         * driving, the aim and RPM are worked out for where the robot WILL be by then.
         */
        public static final double RELEASE_LATENCY_SEC = 0.10;

        /**
         * Hard cap on how much velocity the acceleration term may add to the lead, in/s.
         *
         * <p>The ball inherits the robot's velocity AT RELEASE, not the velocity one belt-travel
         * earlier, so the lead needs {@code v + a * latency}. But {@code a} is a differentiated
         * velocity and therefore the noisiest number in the whole chain. This clamp is a bound on
         * the DAMAGE, not a promise of improvement: 15 in/s is about 10 in of lateral miss at
         * 65 in, so a completely wrong acceleration estimate can never be worse than having no
         * acceleration term at all -- which is where the code was before.
         */
        // 2026-12-13: 15.0 -> 0.0, i.e. THE ACCELERATION LEAD IS OFF.
        //
        // The team shot while moving and reported the misses were one-sided: "it went too much to
        // the left and not to the right". A systematic one-sided miss while moving is a LEAD
        // error, and this is the newest and least validated term in the lead.
        //
        // I justified 15 in/s as "no worse than omitting the term". That was wrong, and the
        // arithmetic says so: omitting the term costs about 4-7 in at 65 in, while a WRONG
        // estimate at a 15 in/s clamp injects up to 10.6 in -- bigger than the CELL's 8.6 in
        // acceptance, and always in one direction. It can be worse than nothing, which is exactly
        // the failure being described.
        //
        // The acceleration comes from differentiating Pinpoint velocity, the noisiest number in
        // the chain, and nobody has yet printed what it actually reads on a full-stick launch.
        //
        // TO RE-ENABLE: print hypot(getFieldAccelX, getFieldAccelY) while driving hard, confirm
        // it is sane and not biased, then set this to about a third of the peak -- 5.0 is a
        // sensible first step and is worth 3.5 in at 65 in. Do it only once the stationary shot
        // is solid, so a regression is attributable.
        public static final double ACCEL_LEAD_CLAMP_IN_S = 0.0;

        /** The team's tested shooting speed (ApexTeleOp / Shoot4Auto). Used by T17. */
        // 2026-12-11: 2350 -> 1900. This is only the PRE-SPIN speed, used before the camera has
        // ranged anything, so it should sit near a typical shot: at the 62 deg hood mid-field
        // (60-70 in of floor) wants 1820-1925 rpm. 2350 was the 78 deg hood's mid-field number
        // and is now a long shot's worth too fast, so READY would arrive and then the wheel would
        // have to spin DOWN for most real shots.
        public static final double DEFAULT_RPM = 1900.0;

        /** Number of velocity samples to average, to fight 56-counts/rev quantisation. */
        public static final int RPM_SAMPLE_COUNT = 5;

        /**
         * Flag a fault when the two flywheel motors differ by more than this many RPM.
         *
         * <p>Both motors drive the same shaft, so they physically cannot disagree. A gap means one
         * is dead, unplugged, or mounted the other way round with {@link #REVERSE_FLYWHEEL_2} set
         * wrong -- in which case they are fighting each other and the averaged reading looks like
         * a merely slow flywheel.
         */
        public static final double MOTOR_DISAGREE_RPM = 300.0;

        /** Current above which, at low RPM, the wheel is treated as jammed. Stall is 9.2 A. */
        public static final double STALL_AMPS = 7.0;

        /**
         * How long the jam condition must hold before it is reported.
         *
         * <p>High current at low RPM is also what a normal spin-up from zero looks like, and a
         * ramp from 0 to 2500 RPM takes most of a second. Without a dwell the banner would appear
         * on every single spin-up, which teaches the pit crew to ignore it.
         */
        public static final double JAM_DWELL_SEC = 1.5;

        /**
         * Safety clamp. Free speed is 6000 RPM, but the whole game lives in roughly
         * <b>1600-2900 RPM</b> on a 4 in wheel -- a 14 ft shot needs only about 7.3 m/s of ball
         * exit speed. Keeping the clamp well above the useful band is fine; it exists to catch a
         * runaway ballistics solution, not to define the operating point.
         */
        // Flywheel RPM. A measured ceiling, not 3000, and the difference is the whole point.
        //
        // 3000 flywheel RPM is 3000/60*56 = 2800 ticks/s, which is EXACTLY 100% of the motor's
        // 6000 RPM free speed through the 2:1 reduction. No loaded motor reaches its free speed,
        // so the old clamp permitted commanding a speed the flywheel can never attain.
        //
        // That is worse than it sounds, because Ballistics uses this value as its in-range test.
        // A solution needing 2900 RPM was reported valid=true, the wheel settled at ~2650,
        // isAtSpeed() never latched, and the fire gate stayed shut forever -- an autonomous
        // waiting on that gate simply hangs, with telemetry reporting "SPINNING" and a valid
        // solution side by side. The clamp protected nothing; it licensed the hang.
        //
        // 2026-12-08: MEASURED with T13 Stage 2 ceiling test: 2919 rpm peak at 12.9 V, so
        // 90% of that = 2627 (headroom for the speed loop to recover after each ball and for a
        // sagging battery late in a match).
        // 2026-12-11: 2627 -> 2400, from a MEASURED ceiling to a USABLE one.
        //
        // 2627 is real (T13 measured 2919 flat out, times 0.9) but it is not usable: the
        // feedforward alone needs 0.98 power at 2627, leaving 67 rpm of correction authority
        // against a per-ball dip of 150-400. So the wheel reaches 2627 once and can never get back
        // there between balls.
        //
        // The number matters because Ballistics uses it as the in-range test. At 2627 the solver
        // reports a VALID solution for shots the wheel can only make once, the fire gate then
        // waits forever for isAtSpeed(), and on a sagging battery it never comes -- which looks
        // like the robot refusing to shoot for no reason. At 2400 the wheel still has ~350 rpm of
        // authority, and at the 62-degree hood 2400 is about 120 in of range, which is further
        // than the arrival angle is any good at anyway.
        public static final double MAX_FLYWHEEL_RPM = 2400.0;

        /**
         * Ramp the commanded RPM rather than stepping it. A step draws close to the motor's 9.2 A
         * stall current for over a second, and doing that while four drive motors are accelerating
         * is how you brown out the Control Hub mid-match. 0 disables ramping.
         *
         * <p>0 since 2026-12-07: the team's working code steps straight to the target with no
         * brownouts, and a ramp only delays READY.
         */
        public static final double RPM_RAMP_PER_SEC = 0.0;
    }

    // ==========================================================================================
    // 4b. FEEDER  (the kicker servo and the transfer belt)
    // ==========================================================================================
    public static final class Feed {

        /**
         * Kicker servo positions, 0..1. <b>TUNE THESE FIRST with T17</b>, and do it with the
         * flywheel OFF -- a kicker that overtravels puts a servo horn into a 2700 RPM wheel.
         *
         * <p>HOME must be clear of the ball path so the transfer can walk the next ball into
         * place. KICK must push one ball fully into the wheel and no further.
         */
        public static final double KICKER_HOME = 0.15;
        public static final double KICKER_KICK = 0.55;

        /**
         * How long the kicker stays out, milliseconds.
         *
         * <p>Long enough for the ball to be taken by the wheel, short enough that the kicker is
         * back before the next ball arrives. Too short and the ball is nudged rather than fed;
         * too long and the kicker blocks the ball behind it. A goBILDA 300-degree torque servo
         * crosses 0.4 of its range in roughly 150 ms unloaded, so 180 allows for the ball's drag.
         */
        public static final double KICK_MS = 180;

        /**
         * How long to wait after returning home before accepting the next shot.
         *
         * <p>This is not just servo travel: it is also the gap in which the flywheel recovers the
         * speed the last ball took out of it, and in which the transfer walks the next ball into
         * position. Keeping it here rather than in the autonomous means every shot gets the same
         * interval whoever is calling.
         */
        public static final double RETURN_MS = 220;

        /** Transfer belt power. Geared 1/6 overall; positive moves balls toward the shooter. */
        public static double TRANSFER_POWER = 1.0;   // not final: T22 tunes the volley feed speed

        /**
         * THE ROBOT HAS NO KICKER (confirmed 2026-12-07), so one shot is one burst of the transfer
         * belt at {@link #TRANSFER_POWER}, this many milliseconds long, after which the belt's
         * BRAKE holds the next ball back while the flywheel recovers.
         *
         * <p>Since 2026-12-07 a burst runs the transfer AND the intake together (the team's
         * feedOn() in Shoot4Auto), and it ends EARLY the moment the flywheel dips by
         * {@link #DIP_RPM}, which is the ball going through the wheel. So this is the LONGEST a
         * burst may run, used only when no dip is seen. Too short and nothing fires; too long and
         * two go in. 500 is a starting guess, NOT a measurement: check it with T17, which shows
         * whether each burst ended on the dip or on this timer.
         *
         * <p>KICKER_HOME, KICKER_KICK and KICK_MS above are only used if a servo named "kicker" is
         * ever added to the robot configuration.
         */
        public static final double FEED_PULSE_MS = 500;

        /**
         * A flywheel drop this many RPM below target counts as one ball going through, and ends
         * the feed burst. 150 is the team's own number (Shoot4Auto DIP_RPM).
         */
        // ---- These four were all tuned at 2350-2450 rpm; the 62-degree hood shoots at
        // ---- 1600-2200, so they are rescaled by the same ratio (about 0.69). CONFIRM WITH T17
        // ---- OR T22 at the real shooting speed: DIP_RPM in particular decides whether a ball is
        // ---- counted at all, and if it is too high the volley never counts its 4 balls and runs
        // ---- on the NO_BALL_MS timeout instead, while too low counts encoder noise as balls.
        // 2026-12-13: 100 -> 75, from a flywheel energy simulation rather than a rescale.
        //
        // The drive chain is pinned down by the code itself: FLYWHEEL_TICKS_PER_REV = 56, a bare
        // goBILDA motor is 28 ticks/rev, and the gearing is 2:1 down -- which also predicts a
        // 3000 rpm ceiling against the 2919 that T13 measured. On that chain, the energy and
        // angular momentum a 25 g POLLEN takes out of the wheel give a per-ball dip of about
        // 105 rpm at the 1650 rpm operating point.
        //
        // That number is firmer than it looks: solving the wheel's unknown inertia from the one
        // real observation we have (T17 counted some dips at DIP_RPM = 150 while running at
        // 2350 rpm) returns a 1650 rpm dip of 105 for ANY assumed loss factor from 1x to 3x the
        // ball's own kinetic energy -- the inertia and the losses cancel.
        //
        // So 100 sat right ON the expected dip, with no margin, and would have under-counted.
        // 75 leaves 30% of margin below it while staying well clear of the encoder noise floor.
        // The asymmetry matters: too HIGH only means the volley runs to its timeout and fires
        // everything anyway, while too LOW counts noise as balls and ends the volley with balls
        // still inside. MEASURE IT with T17 at the real shooting speed.
        public static final double DIP_RPM = 75;

        /** Rapid fire: the wheel must recover to within this of target before the next dip counts. */
        public static final double REARM_RPM = 40;     // was 60 at 2400 rpm

        /**
         * Volley ball counter (2026-12-11): a ball = the wheel falls this far below its latest
         * PEAK. Measured from the peak, not the target, because in a FAST burst the next ball
         * arrives before the wheel is back to target (the old counter said "0 balls" for 4).
         */
        public static double BALL_DROP_RPM = 100;

        /** After a counted ball, the wheel must climb this much off its low point to re-arm. */
        public static double BALL_REARM_RISE_RPM = 30;

        /** One-click volley: how many balls one RT press fires (the robot holds 4). */
        public static final int VOLLEY_BALLS = 4;

        /** Keep feeding this long after the last counted ball so it clears. Shoot4Auto: 250. */
        public static final double AFTER_LAST_MS = 250;

        /**
         * A volley stops after this long even if fewer dips were counted. Balls fed back-to-back
         * can merge into one long dip and be under-counted, so this is the real stop in that case.
         *
         * <p>Measured 2026-12-07 in T17: holding RT emptied all 4 balls in 0.9 s, while the dip
         * count only reached 2, so a 2.5 s volley ran 1.6 s on an empty robot. 1.5 s still leaves
         * a wide margin over 0.9 s.
         */
        // 2026-12-08: 3000. Each ball now waits for the wheel to recover (below), so a full,
        // accurate volley takes longer than 0.9 s. NO_BALL_MS ends it early when the robot is empty.
        public static final double VOLLEY_MAX_MS = 3000;

        /**
         * ONE BALL AT A TIME, AT FULL SPEED (2026-12-08). In the 0.9 s volley the balls followed
         * each other so closely that the wheel never got back to speed: 4 balls made one long
         * dip, so balls 2-4 left slow. Now, during a volley, the feed STOPS (belt BRAKE holds the
         * next ball) when the wheel is more than PAUSE_RPM off target, and STARTS again once it is
         * back within RESUME_RPM -- every ball leaves at the right speed. If the wheel cannot get
         * back within RECOVER_MAX_MS (flat battery), it feeds anyway rather than stall.
         * false = the old non-stop feed.
         */
        // 2026-12-11: BACK TO true. It was set false on 2026-12-09 (commit 1e2484d) to match
        // Shoot4Auto's non-stop feed, and the team then reported "we shoot 4 balls it makes 2"
        // standing still at mid-field -- which is the exact failure the paragraph above describes,
        // and which 1e2484d re-introduced. Four balls through the wheel in 0.9 s is one long dip:
        // ball 1 leaves at the right speed and balls 2-4 leave slow and fall short.
        //
        // FAST is still one click away (gunner's L3) for when emptying the robot matters more than
        // hitting with every ball -- the last seconds of a match, or clearing a jam.
        public static boolean WAIT_FOR_RECOVERY = true;   // L3 toggles to FAST

        /**
         * TeleOp transfer button power when the INTAKE IS OFF, 0..1. Not final: T20 changes it.
         */
        public static double TRANSFER_CLICK_POWER = 1.0;

        /**
         * Transfer power while the INTAKE IS RUNNING, 0..1 (0.30 = 30%). Keeps balls moving up
         * gently instead of slamming them into the flywheel. Not final: tune it in T20.
         */
        public static double TRANSFER_WITH_INTAKE_POWER = 0.40;   // team picked 40% in T20, 2026-12-09
        public static final double PAUSE_RPM = 55;     // was 80 at 2400 rpm
        public static final double RESUME_RPM = 30;    // was 40 at 2400 rpm
        /**
         * The recovery gate gives up after this long and feeds anyway, rather than stalling a
         * volley on a flat battery.
         *
         * <p>Simulation 2026-12-13 says there is a lot of room here. Two bare goBILDA motors
         * geared 2:1 down have about 0.34 Nm at the wheel at 1650 rpm, so the MECHANICAL recovery
         * from a 105 rpm dip is only 8-30 ms. What actually sets the pace is the measurement:
         * RPM_FILTER = 0.6 per loop is a ~43 ms time constant, so the gate reopens after roughly
         * 60-80 ms. Four balls therefore cost well under a second in total.
         *
         * <p>That is the quantitative case for ACCURATE volleys being the default: they buy every
         * ball the right speed for almost no time at all. It is also another argument for the
         * 62-degree hood, which halved the operating RPM -- at 2400 rpm the same motors have only
         * 0.15 Nm left, and recovery takes twice as long.
         */
        public static final double RECOVER_MAX_MS = 400;

        /** Feeding this long with no ball going through = robot empty, volley over. */
        public static final double NO_BALL_MS = 1500;   // 800 ended volleys with balls still inside (team, 2026-12-09)

        /**
         * Intake direction for feeding. TRUE since 2026-12-07: in T17 the intake ran away from the
         * transfer (the team saw R1 intake wrong way, transfer right way). Flip this if a later
         * rewiring reverses it again.
         */
        public static final boolean REVERSE_INTAKE = true;
    }

    // ==========================================================================================
    // 5. TURRET
    // ==========================================================================================
    public static final class Turret {
        /**
         * The turret yaw axis.
         *
         * <p><b>There is no position sensor on this turret.</b> Two continuous-rotation servos
         * drive one ring through a 4.333:1 reduction, and a CR servo has no feedback path out of
         * it, so nothing reports where the turret is pointing. Every constant below exists because
         * of that.
         *
         * <p>The encoder constants that used to live here (TICKS_PER_RAD and a position PID) are
         * gone rather than deprecated. Keeping a plausible-looking TICKS_PER_RAD around a turret
         * with no encoder is how someone ends up tuning against a number that cannot be measured.
         *
         * <p>Backlash, not sensing, is this turret's ultimate accuracy floor: gearbox backlash
         * reflects to the ring divided by the reduction, so at 4.333:1 a fair amount stays visible
         * at the barrel. Prefer one clean external reduction over two, since every stage adds its
         * own. And route the turret wiring with a service loop -- full travel is several turns of
         * the servo output and it will tear out otherwise.
         */
        // ---- WHICH SERVOS ARE FITTED ---------------------------------------------------------
        //
        // false = two CONTINUOUS servos, turret1/turret2, which is what is on the robot today.
        //         There is no position feedback of any kind, so Turret dead-reckons its angle by
        //         integrating the rate it commanded and corrects the drift from vision whenever a
        //         tag is in view.
        //
        // true  = two goBILDA 5-Turn Dual Mode servos (2000-0025-0503, $49.99 each) in their
        //         default POSITION mode. These close the loop INSIDE the servo against their own
        //         potentiometer, so the turret knows where it is the moment it powers on.
        //
        // STRONGLY CONSIDER THE UPGRADE. It has the same speed and torque as the 25-3 servos
        // already fitted (90 RPM at 4.8V, 110 oz-in), costs about $100 for the pair, and deletes
        // dead reckoning, drift, homing and the whole "the turret cannot measure itself" problem
        // in one purchase. No amount of software recovers absolute position on boot without a
        // sensor, and a turret that has lost track of itself cannot even tell that it is about to
        // tear out the camera wiring.
        public static final boolean USE_POSITION_SERVOS = false;

        /**
         * Mechanical travel limits in radians, relative to "straight forward" = 0.
         *
         * <p>On the CR path these guard a dead-reckoned estimate, so they are only as good as the
         * estimate. {@link #LIMIT_MARGIN_RAD} buys some slack; a limit switch would buy certainty.
         *
         * <p>Note for anyone pricing a potentiometer as the cheap fix: +/-170 degrees is 340
         * degrees of travel and the REV-31-1155 pot spans only 270, so it cannot cover this range
         * geared 1:1. Fitting one means cutting travel to about +/-130 degrees.
         */
        // 2026-12-08: the team changed the turret's travel and measured the hard stops by hand from
        // straight forward: 185 deg LEFT, 260 deg RIGHT (445 deg total, more than a full turn).
        // The code stops LIMIT_MARGIN_RAD (10 deg) short of each. Because the travel exceeds 360,
        // most directions are reachable two ways; Turret picks the one inside the limits.
        public static final double MIN_ANGLE_RAD = Math.toRadians(-260);   // furthest RIGHT
        public static final double MAX_ANGLE_RAD = Math.toRadians(185);    // furthest LEFT

        /** Stop driving this far before a limit, to absorb dead-reckoning drift. */
        public static final double LIMIT_MARGIN_RAD = Math.toRadians(10);

        // ---- CR servo PWM --------------------------------------------------------------------
        //
        // MEASURE NOTHING UNTIL THESE ARE SET. The SDK's default PWM range is 600-2400 us, so
        // setPower(x) emits 1500 + 900x microseconds. The goBILDA Dual Mode servo's continuous
        // band is 1000-2000 us, which it reaches at |power| = 0.556 -- so with the default range
        // 44% of the command range does nothing at all, and any gain tuned against it is wrong by
        // about 1.8x. Turret applies these via setPwmRange().
        //
        // Per-servo neutral trim also lives here: if one servo creeps at zero power, shift its
        // range by a few microseconds rather than adding a software offset.
        public static final double PWM_MIN_US = 1000;
        public static final double PWM_MAX_US = 2000;

        /**
         * Each servo alone must turn the turret the SAME way. Confirm with T14, which now starts
         * from these two values: if the turret buzzes or stalls with both running, they are
         * fighting -- flip ONE of them.
         *
         * <p>2026-12-07: servo 2 was set true, and on the robot the two servos turned opposite ways
         * and the turret did not move at all, so servo 2 is no longer reversed. If the turret now
         * turns but LEFT and RIGHT are swapped, flip BOTH flags; if it fights again, flip back.
         *
         * <p>2026-12-08: LEFT and RIGHT were swapped -- T18 auto-aim ran AWAY from the tags and
         * then swept back and forth searching. The team's working TurretAutoAim had found the
         * same thing on Dec 5 ("with false/false, + power turned the turret RIGHT") and fixed it
         * with BOTH true. So both are true: + power = LEFT (counter-clockwise from above).
         */
        public static final boolean REVERSE_SERVO_1 = true;
        public static final boolean REVERSE_SERVO_2 = true;

        // ---- Control -------------------------------------------------------------------------

        // ---- The ring's physical speed ceiling, from the servo datasheet ---------------------
        //
        // This exists because a wrong RATE_AT_FULL_RAD_S is the most damaging single number on
        // this robot, and on 2026-12-08 a wrong one was committed as "measured".
        //
        // The fitted servos are goBILDA 2000-0025-0003 (25-3, Speed). Datasheet no-load speed:
        // 0.11 s/60 deg at 4.8 V, 0.09 at 6.0 V, 0.07 at 7.4 V. The REV Control Hub's servo rail
        // is 5.0 V, which interpolates to 0.107 s/60 deg = 562 deg/s at the servo output.
        //
        // Through the 4.333:1 reduction that is 130 deg/s AT THE RING, carrying nothing.
        /** Servo output speed at full power, no load, at the Control Hub's 5 V rail. */
        public static final double SERVO_FREE_RATE_RAD_S = Math.toRadians(562);

        /**
         * Reduction from servo output to turret ring. <b>COUNTED ON THE ROBOT 2026-12-13: a 26
         * tooth pinion into a 65 tooth ring, so 2.5:1.</b>
         *
         * <p>It was 65/15 = 4.333 here until then, which came from a code comment nobody had
         * checked against the hardware. That mattered: the reduction sets the ring's physical
         * speed ceiling, which clamps {@link #RATE_AT_FULL_RAD_S}, and at 4.333 the clamp was
         * 1.73x too tight -- so a correct measurement would have been silently throttled.
         *
         * <p>The giveaway was arithmetic, not inspection. T16 measured 184 deg/s at the ring; at
         * 4.333:1 that needs 797 deg/s from the servo, which the datasheet only reaches at 7.4 V
         * and the Control Hub's servo rail is 5 V. At 2.5:1 it needs 460 deg/s, comfortably
         * inside the 562 deg/s the servo does at 5 V -- and 184 is then 82% of the ring's no-load
         * ceiling, which is exactly where a loaded mechanism should land.
         */
        public static final double GEAR_REDUCTION = 65.0 / 26.0;

        /**
         * Hard physical ceiling on the ring's rate: no load, no camera, no friction. Nothing
         * measured on this robot can legitimately exceed it, so it is used to clamp
         * {@link #RATE_AT_FULL_RAD_S} below -- see the note there.
         */
        public static final double RING_RATE_CEILING_RAD_S = SERVO_FREE_RATE_RAD_S / GEAR_REDUCTION;

        /**
         * EDIT THIS after running T16 Stage 2. Turret rate at full power, rad/s.
         *
         * <p>Every gain below is expressed against it, and the turret has no encoder, so its angle
         * is worked out by integrating this rate. A wrong value is wrong twice over: commands come
         * out mis-scaled AND the angle estimate drifts.
         *
         * <p><b>History, because it matters.</b> 2026-12-08 committed 6.28 rad/s (360 deg/s) as
         * "T16 Stage 2: a 0.25 s burst turned the turret 90 deg". But 90 deg is also the value
         * T16's screen STARTS at, and 360 deg/s is 2.8x the no-load ceiling above -- the servos
         * physically cannot do it. The default was accepted without measuring. In a 0.25 s burst
         * this ring can turn about 32 deg, not 90.
         *
         * <p>What 6.28 did on the robot: commands came out 3.9x too weak (so KP_RATE = 2.5
         * behaved like 0.64 and a 10 deg error produced 2.6 deg/s of real motion), and the angle
         * estimate credited itself 3.9x the real motion -- about 27 deg of drift per second of
         * slewing, against a vision corrector that can only claw back ~0.5 deg/s. Past
         * MAX_VISION_RESIDUAL_RAD the corrector gives up entirely, the estimate runs into the soft
         * limits, and the limits zero the power: the turret stops dead, or FLIPs for no reason.
         *
         * <p>1.6 rad/s (92 deg/s) is 71% of the no-load ceiling -- a realistic loaded figure for a
         * ring carrying a camera and its service loop. It is deliberately biased LOW: too low
         * over-commands slightly and lets the estimate lag, which vision corrects, whereas too
         * high makes the estimate run away, which vision cannot.
         */
        // 2026-12-13: MEASURED ON THE ROBOT. T16 stage 2, a 0.50 s full-power burst turned the
        // ring 92 degrees = 184 deg/s = 3.21 rad/s. That is 82% of the ring's 225 deg/s no-load
        // ceiling at the now-correct 2.5:1 reduction, which is a believable figure for a loaded
        // turret carrying a camera and its service loop.
        //
        // The history of this one constant is worth keeping, because it has been wrong twice in
        // opposite directions: 6.28 (a T16 default accepted without measuring, 2.8x faster than
        // physically possible), then 1.6 (my datasheet estimate, which was too LOW because the
        // gear ratio it rested on was wrong). The measurement is what settled it.
        private static final double MEASURED_RATE_RAD_S = 3.21;

        /**
         * {@link #MEASURED_RATE_RAD_S}, clamped to what the hardware can physically do.
         *
         * <p>The clamp is not decoration. It is the reason a mis-keyed T16 reading can never again
         * put an impossible number into the one constant that both scales every command and drives
         * the dead-reckoned angle.
         */
        public static final double RATE_AT_FULL_RAD_S =
                Math.min(MEASURED_RATE_RAD_S, RING_RATE_CEILING_RAD_S);

        /**
         * Clamp on commanded rate. No reason to exceed what the servos can actually do -- so it
         * follows the measured full-power rate; {@link #MAX_POWER} is the real speed limit.
         */
        public static final double MAX_RATE_RAD_S = RATE_AT_FULL_RAD_S;

        /**
         * Proportional gain, rad/s of turret rate per rad of error.
         *
         * <p>Expressed as a rate rather than a power because a CR servo is a velocity actuator;
         * that also makes the rotation feedforward exact instead of a gain to tune, which is why
         * the old KV constant is gone.
         *
         * <p>8.0 means a 10-degree error commands 80 deg/s and the output saturates past about 20
         * degrees of error. TUNE ME, and tune it with {@link #MAX_POWER} still at its bring-up
         * value.
         *
         * <p>Not final: T18 changes it live (GP2 Back = turret tune page). The live value is lost
         * when the app restarts -- write the number you like here.
         *
         * <p>2026-12-08: 2.5, the AIM_KV of the team's working TurretAutoAim (same units: deg/s
         * per deg). 8 was ~3x too snappy for an 18 fps camera and wobbled.
         */
        // 2026-12-13: 2.5 -> 4.0. THIS IS WHY THE TURRET "KEEPS MOVING".
        //
        // The ring's breakaway (KS) varies 0.144-0.173 around the circle and KS is set to the
        // maximum, so to move at the hardest spot the commanded power has to clear 0.173 by a
        // real margin. At KP_RATE = 2.5 the smallest aim error that does so is 0.89 deg -- and
        // TOLERANCE_RAD was 1.0 deg. Eleven hundredths of a degree of margin between "cannot
        // move" and "stop moving", so noise walked it in and out of the band forever.
        //
        // At 4.0 the smallest error that moves is 0.56 deg against a 1.2 deg band: 0.64 deg of
        // margin, which settles. Raising the gain is the right lever rather than widening the
        // band, because it buys AUTHORITY near the target instead of giving up accuracy.
        //
        // Simulated across true ring rates from 1.0 to 2.3 rad/s and gear lash from 0 to 5 deg,
        // KP_RATE 4-6 was stutter-free, so 4.0 is inside the flat part of that range.
        // 2026-12-13, SECOND EDIT TODAY: 4.0 -> 3.0, because the team reported overshoot after
        // the first one. They are the measurement and I was not.
        //
        // Simulated against servo lag, which is the thing I had least evidence for:
        //
        //    lag      KP 2.5        KP 4.0        KP 6.0
        //    0.05 s   no overshoot  no overshoot  no overshoot
        //    0.10 s   no overshoot  best          0.55 deg past
        //    0.15 s   no overshoot  1.48 deg past 2.18 deg past
        //    0.25 s   1.79 past     2.89 past     3.45 past
        //
        // So overshoot only appears once the servo lags 0.15 s or more, and at that lag 4.0 is
        // what produces it. Seeing overshoot on the robot is therefore evidence the servos are
        // slower than the 0.05 s I assumed.
        //
        // 3.0 is the compromise: the smallest error that can move the ring is 0.74 deg against a
        // 1.2 deg band, so 0.46 deg of margin -- enough to settle, which 2.5 did not have -- while
        // staying below the gain that overshoots on a slow servo.
        //
        // TUNE IT LIVE in T23: press CIRCLE until the setting reads SPEED (KP), then TRIANGLE to
        // raise or SQUARE to lower. Watch the per-ball aim figures in T22: a standing offset in
        // one direction is T23's aim table, while swinging either side is this gain.
        public static double KP_RATE = 3.0;

        /**
         * Fastest the turret is asked to turn while AIMING.
         *
         * <p>2026-12-11: 90 -> 60 deg/s. 90 was above what the ring can do at all (the ceiling is
         * ~92 deg/s no-load, less loaded), so it never clipped anything and the real limit was
         * MAX_POWER. 60 is a deliberate choice rather than a leftover: the camera rides the turret
         * and a fast slew smears the tags, which is the one thing that loses the lock. Big moves
         * are the FLIP and SEARCH paths' job, and they have their own caps.
         */
        public static final double AIM_MAX_RATE_RAD_S = Math.toRadians(60);

        /**
         * Hysteresis: the turret stops once within {@link #TOLERANCE_RAD} and only moves again past
         * this. Kills twitching on camera noise. 3 deg, as TurretAutoAim's angle hold used.
         */
        // 2026-12-11: 3.0 -> 2.0 deg, keeping 2x TOLERANCE of hysteresis.
        public static double RESUME_RAD = Math.toRadians(2.4);   // 2x TOLERANCE; T23 tunes it

        /** Most the servo power may RISE per loop (smooth starts). Slowing down is instant. */
        // 2026-12-11: 0.08 -> 0.15, and the ramp logic itself was rewritten (see Turret.update).
        //
        // 0.08 was smaller than KS = 0.129, so the FIRST loop of every turret move commanded a
        // power that physically cannot move the ring -- a guaranteed wasted loop. Worse, once
        // MAX_POWER went to 0.85 the ramp became the dominant transient in the whole loop: the
        // lattice 0.08 0.16 ... 0.80 0.85 is 11 loops (220 ms at 50 Hz) to reach full authority,
        // and on a REVERSAL it walked down through nine positive steps before crossing zero --
        // 180 ms, about 6 deg, of driving the WRONG WAY after every direction change.
        public static final double RAMP_PER_LOOP = 0.15;

        /**
         * How far past zero the latency compensation is allowed to carry the aim error.
         *
         * <p>The camera's bearing is 60-150 ms old, so Turret subtracts how far it has turned
         * since the shutter opened. That subtraction uses {@link #RATE_AT_FULL_RAD_S} to model the
         * servos, and if the model over-states the turret's speed the subtraction overshoots the
         * raw error and the compensated error COMES OUT WITH THE OPPOSITE SIGN. The turret then
         * drives away from a target it was already pointing at, the next frame says the same thing
         * again, and that is a limit cycle -- the stutter.
         *
         * <p>Physically the compensation can only ever REMOVE error. Clamping it to leave at most
         * this much overshoot means a servo model wrong by 4x still converges, just slower. It
         * costs nothing when the model is right.
         */
        public static final double MAX_COMP_OVERSHOOT_RAD = Math.toRadians(3.0);

        /**
         * Low-pass on the chassis heading rate BEFORE it is used as the turret feedforward.
         *
         * <p>This is the stutter fix, and it is surgical on purpose. When the turret is on target
         * the P term is zero (the hysteresis holds it), so the ONLY thing left in the rate command
         * is {@code -headingVelRad} -- raw Pinpoint heading rate, sampled once a loop, unfiltered.
         * Its noise floor while driving is a few deg/s, and every time it crosses
         * {@link #MIN_RATE_RAD_S} the commanded power jumps discontinuously from 0 to 0.148, which
         * is ABOVE the measured breakaway of {@link #KS}. The turret takes a real step, then stops,
         * then steps again: a 10-25 Hz twitch, audible and visible. That is the stutter.
         *
         * <p>Filtering here rather than widening MIN_RATE_RAD_S is deliberate. Widening the gate
         * breaks the loop: the gate would have to open above {@code KP_RATE * RESUME_RAD} =
         * 2.5 * 2 deg = 5 deg/s, and then any error between RESUME_RAD and (gate / KP_RATE) commands
         * a rate too small to pass -- the turret goes DEAD in that band while isOnTarget() is still
         * false, so READY never lights. Filtering the noise at its source has no such band.
         *
         * <p>0.25 per loop at ~45 Hz is a ~60 ms time constant: it cuts the noise to about a third
         * and costs ~2 deg of transient lag at a brisk 45 deg/s chassis turn, which the P term
         * removes within one camera frame.
         */
        public static final double HEADING_FF_FILTER = 0.25;

        /**
         * Deadband on the FILTERED heading rate, below which the feedforward is treated as zero.
         *
         * <p>Belt and braces with {@link #HEADING_FF_FILTER}: the filter shrinks the noise, this
         * stops whatever is left from reaching the servos at all. A real chassis turn of 30 deg/s
         * loses 4 deg/s of cancellation (13%), which the P term covers. Noise never gets through.
         *
         * <p>It sits on the FEEDFORWARD ONLY. The P term's path to the servos is untouched, so
         * the turret can still make arbitrarily small aim corrections.
         */
        public static final double HEADING_FF_DEADBAND_RAD_S = Math.toRadians(4.0);

        /**
         * Deadband on the LINE-OF-SIGHT rate feedforward, below which it is treated as zero.
         *
         * <p>The companion to {@link #HEADING_FF_DEADBAND_RAD_S}, and it exists for the same
         * reason: the LOS rate is computed from Pinpoint velocity, so its noise would otherwise
         * reach the servos through the same path that used to buzz them.
         */
        public static final double LOS_FF_DEADBAND_RAD_S = Math.toRadians(2.0);

        /** A latched stall releases after this long, so one false trip cannot end the match. */
        public static final double STALL_RETRY_SEC = 1.0;

        /**
         * Above this translation speed the stall test is skipped entirely.
         *
         * <p>The test compares the camera bearing against the turret's modelled motion, and while
         * the robot TRANSLATES the bearing to a fixed target sweeps on its own at the
         * line-of-sight rate (32 deg/s at 65 in and 40 in/s). Over a 55 ms frame that is 1.8 deg
         * of bearing change the turret did not cause -- comparable to STALL_MIN_MODELLED_RAD, so
         * it would corrupt the comparison in both directions. A stall matters most on a parked
         * robot lining up a shot; while driving, a false positive is far worse than a missed one.
         */
        public static final double STALL_MAX_SPEED_IN_S = 8.0;

        /**
         * Consecutive camera frames showing far less turret motion than commanded before the
         * turret is declared STALLED.
         *
         * <p>Why this is not optional at {@link #MAX_POWER} = 0.85: {@code powerToRate()} credits
         * the dead-reckoned angle with motion for any power above KS, and nothing checks it. If the
         * ring is physically blocked -- a tight spot, a hard stop, a jammed cable, two servos
         * fighting -- the estimate runs away at up to 76 deg/s while the turret stands still. The
         * {@link #MAX_VISION_RESIDUAL_RAD} budget of 30 deg is then spent in 0.4 s, after which
         * {@code correctAngleFromVision} rejects every sighting FOREVER and the soft limits, which
         * are enforced against that estimate, zero the power. The turret stops dead and the screen
         * shows a plausible angle. This detector is the only thing that can see it, because the
         * camera is the only sensor that observes the turret at all.
         */
        public static final int STALL_FRAMES = 5;

        /** Modelled motion below which a frame is not evidence either way (too small to judge). */
        public static final double STALL_MIN_MODELLED_RAD = Math.toRadians(2.0);

        /** Measured motion under this fraction of the modelled motion counts as "not moving". */
        public static final double STALL_RATIO = 0.25;

        /**
         * The turret's share of the CELL's error budget, INCHES AT THE TARGET.
         *
         * <p>The fire gate used to be a fixed 1.0 degree, which is the wrong shape: one degree is
         * 1.1 in of miss at 65 in but 2.4 in at 140 in, so a single angle is simultaneously too
         * strict near and too loose far. Worse, it was the binding constraint on moving shots --
         * with the line-of-sight feedforward and its latency compensation the aim error while
         * strafing at 60 in/s settles around 2 in, comfortably inside the CELL's 5.6 in
         * acceptance, and yet a 1.0 degree gate refused the shot.
         *
         * <p>5.24 in is the EQUAL SPLIT of what is left after the ballistic scatter:
         * sqrt(8.2^2 - 3.50^2) / sqrt(2), using the MEASURED 20 in side-to-side opening. It was
         * 2.72 while CELL_ACCEPTANCE_IN was wrongly taken from the 14 in dimension.
         *
         * <p>Splitting it equally between the turret and odometry keeps the property that makes
         * the memory feature work: {@code getFireDriftBudgetIn()} stays positive at every range
         * instead of collapsing past 80 in, and it is now 5.2-7.3 in rather than 2.7.
         */
        // 2026-12-13: 5.24 -> 3.5 in. The equal split against the CELL's full acceptance is the
        // right number for "will it go in at all", but the team wants it CENTRED so the ball
        // bounces and stays rather than catching the straps at the edge. 3.5 in aims at the
        // middle while leaving the memory a workable budget.
        public static final double FIRE_SHARE_IN = 3.5;

        /** Floor on the scheduled fire band. Below this the turret cannot reliably settle. */
        public static final double FIRE_TOL_MIN_RAD = Math.toRadians(1.0);

        /** Ceiling on it, so a very close shot cannot open the gate arbitrarily wide. */
        // 2026-12-13: 3.0 -> 2.0 deg. "aim more to the middle so the ball can actually bounce
        // and stay in -- when its in the corner its not hitting the actual thing but the straps
        // around the bin."
        //
        // That is a real distinction the acceptance arithmetic misses: a ball that technically
        // clears the opening but arrives near a corner hits the webbing instead of dropping in.
        // The old 3.0 deg cap allowed 3.4 in off centre at 65 in; 2.0 allows 2.3 in. Affordable
        // only because the turret now SETTLES at 1.2 deg (see KP_RATE) -- before that, a 2 deg
        // gate would simply never have opened.
        public static final double FIRE_TOL_MAX_RAD = Math.toRadians(2.0);

        /** Sweep speed while searching for the HIVE: slow enough that the camera catches it. */
        public static final double SCAN_RATE_RAD_S = Math.toRadians(45);

        /** After losing the HIVE, hold still this long before sweeping (ignores short dropouts). */
        public static final double SCAN_DELAY_SEC = 0.4;

        /**
         * Smallest power that makes the turret actually move -- the static-friction floor.
         *
         * <p><b>MEASURE THIS with T16 before tuning KP_RATE.</b> Through a high-reduction servo
         * gearbox static friction is large next to the servo's output, so a purely proportional
         * loop parks a degree or two short of the setpoint and never arrives. Adding the floor is
         * the standard fix for exactly that symptom.
         *
         * <p>0.129 measured with T16 on 2026-12-07 (one ramp, turning left). Raise it if repeat
         * ramps from other angles or the other direction come out larger -- keep the largest.
         */
        // 2026-12-13: 0.129 -> 0.173. MEASURED EIGHT TIMES by the team, at four turret positions
        // in both directions, as T16 has always told people to do:
        //
        //   fwd/left   0.153     qtr-R/left   0.173   <- the largest, and the one that is used
        //   fwd/right  0.149     qtr-R/right  0.149
        //   qtr-L/left 0.163     half/left    0.172
        //   qtr-L/right 0.159    half/right   0.144
        //
        // EVERY ONE of them is above the 0.129 that was committed on 2026-12-08 from a single
        // ramp turning left. The lowest is 12% higher.
        //
        // This was about to stop the robot firing at all. KS is the floor of rateToPower, so with
        // it set BELOW the real breakaway the code sends a power the turret cannot act on: at
        // 0.129 the commanded power only passes the real 0.173 floor once the aim error exceeds
        // 1.85 deg, so the turret STALLS at 1.85 deg and can never reach TOLERANCE_RAD = 1.0 deg.
        // isOnTarget() would never return true and READY would never light.
        //
        // It did not show up before today because the fire gate used to be the wider RESUME_RAD
        // (3.0 deg, and 1.85 is inside that). Tightening the gate to TOLERANCE_RAD on 2026-12-11
        // is what turned a slow turret into one that cannot finish -- so this pair of changes has
        // to travel together.
        //
        // The LARGEST is used, not the mean, and the asymmetry is why: too high costs a little
        // extra power at the ring's easy spots, which vision corrects within a loop. Too low means
        // the turret cannot close the last degree ANYWHERE, which is a lost match.
        //
        // Spread is 0.029 across the whole ring, so the ring is mechanically even and there is no
        // tight spot to chase.
        public static final double KS = 0.173;

        /**
         * Rates below this are not worth breaking stiction for; command zero instead.
         *
         * <p>The rotation feedforward applies {@code -headingVelRad} even inside the error
         * deadzone, and the Pinpoint's heading rate is never exactly zero -- IMU bias and noise
         * give a few tenths of a degree per second on a parked robot. Without this gate the KS
         * floor gets applied to that noise, holding both servos at their breakaway threshold with
         * the sign flipping at loop rate: an audible buzz, wasted current, and a random walk in
         * the dead-reckoned angle for most of a match.
         *
         * <p>2 deg/s is below any rotation worth tracking and comfortably above the noise.
         */
        public static final double MIN_RATE_RAD_S = Math.toRadians(2.0);

        /** Considered "on target" within this angular error, and the P term's deadzone. */
        // 2026-12-11: 1.5 -> 1.0 deg. The loop parks wherever this band puts it, so the band IS
        // the residual aim error: simulated tail error fell from 1.24 deg to 0.84 deg. Affordable
        // only now that MAX_POWER lets the turret actually reach the band instead of crawling at
        // the KS floor.
        // 2026-12-13: 1.0 -> 1.2 deg, paired with KP_RATE 4.0 above. The invariant to preserve
        // is that the band must be comfortably WIDER than the smallest error the mechanism can
        // actually correct, or the loop hunts. See the note on KP_RATE.
        public static double TOLERANCE_RAD = Math.toRadians(1.2);   // not final: T23 tunes it

        /**
         * Output clamp. <b>0.3 is the bring-up value and it is deliberate</b> -- the accepted
         * order for a vision turret is: soft limits, then the friction floor, then KP with no
         * derivative at reduced power, then confirm direction, and only then raise the ceiling.
         * Raise toward 0.85 once it tracks without oscillating.
         *
         * <p>Not final: T18 changes it live (GP2 Back = turret tune page). The live value is lost
         * when the app restarts -- write the number you like here.
         */
        // 2026-12-11: 0.3 -> 0.85.
        //
        // 0.3 power is a REAL rate of 18 deg/s, and that 18 deg/s has to pay for two things at
        // once: the aim correction, and cancelling the chassis's own rotation (the `rate +=
        // -headingVelRad` feedforward). Cancelling a chassis turn of just 16 deg/s already uses
        // all of it -- so turning the robot faster than a slow walk left nothing for aiming and
        // the turret fell behind and lost the tags. That is the "loses lock while driving".
        //
        // It also strangled the search sweep: SCAN_RATE_RAD_S asks for 45 deg/s, and 0.3 can only
        // deliver 18, so every acquisition took 2.5x as long as intended.
        //
        // 0.85 leaves a little below full travel for the ramp to work in. Simulated against true
        // ring rates from 1.0 to 2.3 rad/s it settles a 25 deg step in 0.7-2.0 s with no power
        // reversals, where 0.3 took 1.1-2.6 s and dithered at the slow end.
        public static double MAX_POWER = 0.85;

        /**
         * AIM OFFSET by distance, measured with T23: {camera-to-tags inches, degrees}. + = aim more
         * LEFT. Fixes a shooter that does not point exactly where the camera points (the muzzle
         * sits beside the lens, the ball curves, the mount is a bit twisted). Between points it is a
         * straight line; past the ends it stays at the end value, so ONE point = the same offset
         * everywhere. Empty = no offset. T23 prints the line to paste here.
         */
        public static double[][] AIM_OFFSET_TABLE = {};

        // ---- Vision as the position sensor ---------------------------------------------------

        /**
         * Prefer the camera-frame bearing error over the dead-reckoned one while vision is fresh.
         *
         * <p>Leave this true. The camera is bolted to the turret, so the target's bearing in the
         * camera frame IS the aiming error, and servoing on it removes the drifting estimate from
         * the aiming path entirely. Set it false only to test dead reckoning on its own.
         */
        public static final boolean PREFER_VISION_ERROR = true;

        /**
         * How long a vision sighting is trusted as the live error signal, from frame CAPTURE.
         *
         * <p>2026-12-08: was 0.15 s. At 1280x720 the camera gives ~18 fps and a frame is already
         * 60-150 ms old when it arrives, so 0.15 kept expiring between frames: the turret flipped
         * between the camera error and the dead-reckoned one every few loops -- two different
         * answers, i.e. side-to-side twitching. The error is now latency-compensated (Turret
         * subtracts the turn since the frame), so holding it longer is safe.
         */
        public static final double VISION_FRESH_SEC = 0.35;

        /** Weight given to each vision-derived absolute turret angle. */
        public static final double VISION_CORRECT_ALPHA = 0.03;

        /**
         * Half-width of the sweep used to find the HIVE when there is no sighting.
         *
         * <p>Centred on the last place the target was believed to be, so a narrow arc beats
         * crossing the whole travel. 45 degrees each way covers a badly-set turret zero or a
         * pre-aim built on an approximate HIVE position, while still re-crossing the target about
         * twice a second at the bring-up power.
         */
        public static final double SEARCH_ARC_RAD = Math.toRadians(45);

        // ---- FLIP: past a limit, spin the other way round to the far side (2026-12-09) -------
        //
        // The travel is 185 left + 260 right = more than a full turn, so every direction can be
        // reached. When the HIVE goes past a limit (the robot turned), the turret spins the
        // OTHER way, all the way round, and picks the HIVE up on the far side. If it sees our
        // HIVE on the way, it stops and locks on right there. The same happens while searching:
        // a sweep that reaches a limit turns round and crosses the whole travel to the other one.

        /** Turret speed during a flip, rad/s. Fast, but slow enough for the camera to catch tags. */
        public static double FLIP_RATE_RAD_S = Math.toRadians(150);
        /** Power cap during a flip / full sweep (MAX_POWER is for smooth aiming, too slow here). */
        // 2026-12-11: 0.6 -> 0.8. At 0.6 the flip ran at 49.6 deg/s however fast FLIP_RATE asked,
        // so spinning 300 deg round to the far side took 6.0 s -- a fifth of an autonomous.
        public static double FLIP_MAX_POWER = 0.8;
        /** Start a flip only once the HIVE is this far past a limit (no flip-flopping on it). */
        public static final double FLIP_TRIGGER_RAD = Math.toRadians(5);
        /** A flip is finished this close to its goal. */
        public static final double FLIP_DONE_RAD = Math.toRadians(8);
        /** Search: speed of the full limit-to-limit sweep once the short arc found nothing. */
        public static double FULL_SCAN_RATE_RAD_S = Math.toRadians(45);   // 90 smeared the tags: never locked

        /**
         * Reject a vision-derived turret angle this far from the current estimate. A residual
         * larger than the mechanical travel is a bad sighting or a bad field estimate, not a
         * correction, and folding it in would throw the estimate somewhere the turret cannot be.
         */
        public static final double MAX_VISION_RESIDUAL_RAD = Math.toRadians(30);

        // ---- Position-servo path (only read when USE_POSITION_SERVOS is true) ----------------

        /** Servo position corresponding to turret angle 0. */
        public static final double POS_SERVO_CENTRE = 0.5;

        /**
         * Radians of TURRET rotation per full 0..1 of servo position.
         *
         * <p>The 5-turn servo sweeps 1800 degrees over its full range; through the 4.333:1 turret
         * reduction that is about 415 degrees of ring travel, hence 7.24 rad. Confirm on the robot
         * by commanding 0.0 and 1.0 and measuring the ring with a protractor.
         */
        public static final double POS_SERVO_RAD_PER_UNIT = 7.24;
    }

    // ==========================================================================================
    // 6. CAMERA MOUNT  (for turning an AprilTag sighting into a field coordinate)
    // ==========================================================================================
    public static final class Camera {
        /**
         * Camera lens position relative to the odometry tracking point, robot frame, INCHES.
         * TUNE ME (tape measure).
         */
        public static final double X_IN = 5.0;    // forward of tracking point
        public static final double Y_IN = 0.0;    // left of tracking point
        public static final double Z_IN = 16.0;    // above the floor

        /**
         * Which way the camera points, relative to robot forward, in DEGREES, CCW positive.
         * 0 = straight ahead. If you mount the camera ON the turret, set
         * {@link #MOUNTED_ON_TURRET} true instead and this becomes the offset from turret-zero.
         */
        public static final double YAW_DEG = 0.0;

        /**
         * True if the camera rotates with the turret. A turret-mounted camera keeps the target
         * centred (great for range accuracy) but loses the target whenever the turret slews.
         * A chassis-mounted camera with a wide FOV is easier to make reliable -- start there.
         */
        public static final boolean MOUNTED_ON_TURRET = true;

        /**
         * Stream resolution. <b>640x400, not 640x480</b>, and the distinction matters.
         *
         * <p>The OV9281 is a <b>16:10</b> sensor: 1280x800 native. 640x400 is an exact 2x2 bin of
         * the full sensor, so it keeps the entire 70-degree horizontal field of view and
         * {@link #FX} scales by exactly 0.5. A 4:3 mode like 640x480 cannot come from a 16:10
         * sensor without cropping or anamorphic scaling, either of which changes the field of view
         * by an amount nothing in this file would know about -- and {@link #fxAt} would then be
         * quietly wrong, which means every computed range is quietly wrong.
         *
         * <p>Half resolution also quarters the pixels the Control Hub has to threshold, and all
         * processing is on the Hub.
         *
         * <p><b>2026-12-08: the camera on the robot REFUSES 640x400 MJPEG</b> (T18 crashed with
         * "Camera does not support requested resolution for format MJPEG"). Its MJPEG list starts
         * 1280x800 @ 120, 1280x720 @ 120. 1280x720 is what the team's working TurretAutoAim used,
         * so that is what we ask for. It is a vertical crop of the 1280x800 sensor, so the pixel
         * scale is unchanged: see {@link #fyAt}.
         */
        public static final int WIDTH  = 1280;
        public static final int HEIGHT = 720;

        // ---- Lens intrinsics: Arducam B0332 / OV9281 ------------------------------------------
        //
        // PROVISIONAL -- derived from the datasheet, not measured. Run tools/vision/calibrate.py
        // and replace these with the result; expect FX in the 905-940 range at 1280 wide.
        //
        // Arducam gives the B0332's M12 lens as 70 degrees HFOV, EFL 2.8 mm, on a 1/4" 1280x800
        // sensor with 3 um square pixels. So
        //
        //     FX = (width/2) / tan(HFOV/2) = 640 / tan(35 deg) = 914   at 1280 wide
        //                                                      = 457   at 640 wide
        //
        // FX and FY are equal because the pixels are square, and the principal point is taken as
        // the image centre. A real calibration will move all four a little.
        //
        // WHAT WAS HERE BEFORE, AND WHY IT WAS DANGEROUS: the Logitech C270's table values,
        // FX = 822.317 at 640 wide. That is 1.80x the truth for this lens, and since every range
        // in both the ball tracker and the AprilTag solver is directly proportional to focal
        // length, it made every distance read 80% long -- with nothing erroring and the overlay
        // still looking correct. The camera was swapped for the Arducam; these numbers were not.

        /** Reference resolution these intrinsics apply at. */
        public static final int CAL_WIDTH  = 640;
        public static final int CAL_HEIGHT = 400;

        public static final double FX = 457.0;
        public static final double FY = 457.0;
        public static final double CX = 320.0;
        public static final double CY = 200.0;
        /**
         * Degrees the camera is tilted UP from level. Measure with a phone level app.
         *
         * <p>2026-12-08: the team re-mounted the camera at 42.5 deg up (was 12). At 1280x720 the
         * camera sees about 43 deg top to bottom, so it now sees from ~21 deg to ~64 deg above
         * level. A tag is in view only while (tag height above lens) / (distance) is above
         * tan(21 deg) = 0.39 -- e.g. a tag 24 in above the lens drops out of the bottom of the
         * picture beyond about 60 in. If the HIVE disappears at long range, lower the camera.
         * Used to turn the tag's in-picture elevation into its height, so it must match the mount.
         */
        public static final double PITCH_DEG = 42.5;

        /**
         * Turret rotation axis, relative to the robot's tracking point, INCHES (+X forward, +Y left).
         * Only used when MOUNTED_ON_TURRET is true. In that case X_IN / Y_IN above mean the lens
         * offset FROM THE PIVOT, measured with the turret pointing straight ahead.
         */
        public static final double TURRET_PIVOT_X_IN = 0.0;
        public static final double TURRET_PIVOT_Y_IN = 0.0;

        /**
         * Intrinsics scale LINEARLY with capture resolution, and forgetting that is an easy and
         * invisible bug: using 640x480 numbers on a 320x240 image doubles every computed distance,
         * and nothing errors.
         *
         * <p>So never read {@link #FX} directly in code that captures at some other resolution --
         * call these instead, passing the resolution actually requested from the camera.
         *
         * <p>Worked example: at 320x240, FX becomes 411.16 and the principal point becomes
         * (159.75, 121.25).
         */
        public static double fxAt(int captureWidth)  { return FX * captureWidth  / (double) CAL_WIDTH; }
        /**
         * Scales with WIDTH, like fx. Square pixels: a 2x2 bin halves both, and a crop (1280x720
         * out of a 1280x800 sensor) changes neither -- scaling fy by height would make it 10% wrong
         * at 720 and put a 10% error into every tag range.
         */
        public static double fyAt(int captureWidth)  { return FY * captureWidth  / (double) CAL_WIDTH; }
        public static double cxAt(int captureWidth)  { return CX * captureWidth  / (double) CAL_WIDTH; }
        public static double cyAt(int captureHeight) { return CY * captureHeight / (double) CAL_HEIGHT; }

        /**
         * Manual exposure keeps AprilTags sharp while the robot moves. TUNE ME.
         *
         * <p>These apply only to a <b>UVC webcam</b> via {@code ExposureControl}/{@code GainControl}.
         * Those classes do not exist for a Limelight -- the 3A has a rolling shutter and you set a
         * short fixed exposure and raised gain in the <b>Limelight web UI's pipeline Input tab</b>
         * instead. The need is the same: on auto-exposure, a moving robot smears tags into
         * unreadability exactly when you need them.
         */
        public static final long EXPOSURE_MS = 6;
        public static final int  GAIN        = 250;

        /**
         * Limelight result poll rate, Hz. Valid 1-250, SDK default 100.
         *
         * <p>Must be set <b>before</b> {@code start()} -- {@code setPollRateHz()} silently does
         * nothing if the poller is already running, with no exception and no log. Note the interval
         * is computed with integer division, so rates that do not divide 1000 evenly end up slightly
         * faster than requested.
         */
        public static final int LIMELIGHT_POLL_HZ = 100;
    }

    // ==========================================================================================
    // 7. HIVE TRACKING
    // ==========================================================================================
    public static final class Hive {
        /**
         * The BIOBUZZ CELL AprilTag clusters are named. Leave null to accept ANY cluster, which is
         * the right thing to do until you have read the cluster names off your own field with
         * {@code T4_HiveTrackerTest}. Then set this to your alliance's HIVE cluster short name so
         * you never lock onto the opponent's HIVE.
         */
        public static final String TARGET_CLUSTER_SHORT_NAME = null;

        /**
         * Low-pass filter on the target's estimated field position. 0 = never update (frozen),
         * 1 = trust every frame completely (jittery). 0.35 is a good start.
         */
        public static final double POSITION_FILTER_ALPHA = 0.35;

        /**
         * Reject a sighting if fewer than this percent of the cluster's member tags were found.
         * A 1-of-4 sighting still gives a full 6DOF pose but it is noisier. 25 accepts everything.
         */
        public static final int MIN_PERCENT_CLUSTER_FOUND = 25;

        /**
         * After this long with no sighting we stop trusting the dead-reckoned target estimate.
         * Within this window, odometry carries the aim through the gap.
         */
        // SUPERSEDED 2026-12-11 by the motion-gated memory below. Kept because other code and
        // docs still refer to it, and because it is still the right answer to "is this sighting
        // recent enough to call LIVE".
        public static final double MAX_ESTIMATE_AGE_SEC = 1.5;

        // ---- THE HIVE IS A FIXED STRUCTURE, SO REMEMBER WHERE IT IS ------------------------
        //
        // The old rule was a 1.5 s clock: lose sight of the CELL for 1.5 s and hasTarget() went
        // false, which killed the ballistic solution, the commanded RPM and the fire gate all at
        // once, and started the turret sweeping. For a FIXED target that is throwing away good
        // information for no reason.
        //
        // The result that makes a long memory defensible: a CONSTANT odometry error cancels
        // exactly here. The aim is computed as a bearing from the robot to the target, both
        // expressed in the same odometry frame, so any rigid rotation-plus-translation of that
        // whole frame leaves the bearing unchanged. Only the error that ACCUMULATES BETWEEN the
        // last sighting and the shot reaches the aim. So the right gate is not wall-clock age --
        // it is how far the robot has driven and turned since the latch.
        //
        // Hence a drift PROXY rather than a timer. All four coefficients are set pessimistically
        // and are meant to be measured; getDriftLateralIn() is on the gunner's screen so a wrong
        // coefficient shows up as "drift 0.3 in" while the shots visibly miss.

        /** A sighting this fresh counts as LIVE. Matched to Turret.VISION_FRESH_SEC. */
        public static final double LIVE_SEC = 0.35;

        /**
         * Absolute ceiling on the memory, seconds. A backstop only -- the drift proxy is the real
         * gate. Long, because for a fixed target time alone is not what invalidates the estimate.
         */
        // 2026-12-13: 30 -> 150 s, i.e. longer than a whole match, which makes it a backstop
        // rather than a gate. "dont make some stupid memory system that uses the time it is
        // looking at it and stuff like that, ill break when we switch sides and shoot on the
        // other side after a tip."
        //
        // That instinct is right and the design already follows it. What invalidates the memory
        // is DISTANCE DRIVEN and ROTATION TURNED since the last sighting (getDriftLateralIn),
        // not a clock -- because the HIVE does not move, so a robot that has not moved has a
        // perfect memory however long it has been. The only honest time term is IMU bias, and
        // that is already inside the drift proxy as HEAD_DRIFT_PER_SEC.
        //
        // Switching targets does not go through this at all: a tip swaps which CELL faces up,
        // which is a DIFFERENT TAG CLUSTER, and HiveTracker drops the estimate the moment the
        // locked cluster changes. TipAuto also calls resetEstimate() straight after the tip. So
        // shooting the other side after a tip re-acquires from scratch, as it should.
        public static final double MEMORY_MAX_SEC = 150.0;

        /** Lateral error, inches, per inch of path driven since the latch (wheel slip, pod slip). */
        public static final double POS_DRIFT_PER_INCH = 0.020;

        /** Lateral error, inches, per second since the latch, from position noise alone. */
        public static final double POS_DRIFT_PER_SEC = 0.0;

        /**
         * Heading error, radians, per radian of NET rotation since the latch.
         *
         * <p>NET and signed, not total: a yaw-scale error means measured = (1 + eps) * true, so
         * turning back and forth CANCELS. Totalling the absolute turn instead would make the proxy
         * pessimistic by an order of magnitude on a robot that counter-turns, and the memory would
         * be thrown away constantly for no reason. The path length above is the opposite -- total
         * and unsigned, because slip does not cancel.
         */
        public static final double HEAD_DRIFT_PER_RAD = 0.010;

        /** Heading error, radians per second, from IMU bias on a parked robot (~0.02 deg/s). */
        public static final double HEAD_DRIFT_PER_SEC = 3.5e-4;

        /**
         * Half-width of the CELL opening the ball has to fit through, inches, after the ball's own
         * diameter is taken off: (14 in - 3.6 in NECTAR) / 2.
         */
        // MEASURED 2026-12-13: the CELL opening is 14 in UP and 20 in SIDE TO SIDE.
        //
        // Which dimension matters depends on which error you are budgeting, and I had been using
        // the wrong one. This constant budgets LATERAL aim error -- left and right at the CELL --
        // so it takes the SIDE-TO-SIDE dimension: (20 - 3.6)/2 = 8.2 in of half-width for NECTAR,
        // 8.6 for POLLEN. 5.20 came from the 14 in dimension and was too tight by 58%.
        //
        // The 14 in dimension is still the right one for the ARRIVAL ANGLE, because that error
        // lives in the vertical plane of the trajectory: (14 - 2.8)/2 = 5.6 in over the tube's
        // 12.04 in of depth is +/-25 degrees, which is what sets the 28-76 in usable range at the
        // 62 degree hood. Both numbers are real; they just answer different questions.
        public static final double CELL_ACCEPTANCE_IN = 8.2;

        /** Share of the acceptance window spent on ballistic scatter (RPM jitter, ball to ball). */
        public static final double BALLISTIC_SHARE_IN = 3.50;

        /**
         * Expected drift beyond which the memory is good enough to AIM on but not to FIRE on.
         *
         * <p>Firing uses a budget computed per-range instead (see getFireDriftBudgetIn), because
         * the turret's own angular tolerance costs more inches the further away the CELL is. This
         * constant is the looser gate: past it, stop aiming on the memory altogether.
         */
        public static final double AIM_DRIFT_BUDGET_IN = 24.0;

        /**
         * Aim point offset above the cluster origin, inches. The cluster origin is already at the
         * centre of the CELL opening in BIOBUZZ, so 0 is correct. Use this only if empirical
         * testing shows you are consistently low or high.
         */
        public static final double AIM_Z_BIAS_IN = 0.0;

        /**
         * Roughly where the HIVE sits before anybody has tipped it, field inches.
         *
         * <p>Used only to <b>pre-aim the turret open loop during init</b>, so it is already
         * pointing near the target when vision starts looking. Vision takes over the instant it
         * sees a cluster, so a few inches of error here costs nothing but a little slew.
         *
         * <p>It is emphatically <b>not</b> an aim point. The HIVE is bi-stable and relocates every
         * time it tips, which is exactly why the whole vision architecture measures the target
         * live instead of trusting a field constant. Never feed this to the ballistics.
         *
         * <p>CONFIRM THIS: it is taken from a comment in BasicCompAuto rather than measured. Read
         * the real value off the Pedro visualiser, or off T4's reported field estimate with the
         * robot at a known pose.
         */
        // CORRECTED 2026-12-13 from a tape measure. The team measured the floor distance from
        // the muzzle to the upward CELL at the red start pose as **43 in**. The old (22.7, 88.2)
        // put it 23.2 in away -- 20 inches wrong.
        //
        // Only the DISTANCE was measured, so the bearing is carried over from the old constant
        // and the position below is "the old direction, at the right range". That it lands on
        // y = 71.9, essentially the field's centre line, is a good sign: the manual describes a
        // single central HIVE Structure (TU13 9.2), which the old value never fitted.
        //
        // This is used ONLY to pre-aim the turret at init and to centre the search sweep, so a
        // few degrees of bearing error costs a little slew and nothing else. If someone measures
        // the bearing too, put the exact position here.
        public static final double NOMINAL_FIELD_X = 34.0;
        public static final double NOMINAL_FIELD_Y = 71.9;

        // ---- Tag centroid -> CELL opening centre -------------------------------------------
        // Every cluster member sits at (x, 7.1874, -5.622) inches from the cluster origin, with x
        // in {-6.5, -2.75, +2.75, +6.5}. Those MAGNITUDES came out of the compiled SDK binary and
        // are solid. See BiobuzzTags.
        //
        // What is NOT solid is how the cluster plane's axes map onto our +forward/+left/+up frame,
        // because the SDK does not document it. So the two constants below carry the right
        // magnitudes with a physically-reasoned sign, and are tunable.
        //
        // The reasoning: the tags are on the BOTTOM face of the CELL and the opening faces UP, so
        // the origin should be above the tags. If T4 shows the aim is consistently high or low by
        // about 7 inches, flip UP's sign. If it is consistently near or far by about 5.6 inches,
        // flip FORWARD's. One test tells you both.

        /** Origin offset above the tag centroid, inches. Magnitude verified; sign to confirm. */
        public static final double CELL_OFFSET_UP_IN = 7.1874;

        /** Origin offset beyond the tag centroid, inches. Magnitude verified; sign to confirm. */
        public static final double CELL_OFFSET_FORWARD_IN = 5.622;

        /**
         * Scale on the sideways per-member correction. 1.0 is correct.
         *
         * <p>Set it to 0 to disable the correction entirely as a diagnostic: because the four x
         * offsets are symmetric and sum to zero, seeing all four tags makes this correction a no-op
         * anyway. So if aiming is good with four tags visible and biased sideways with one, this
         * constant -- and the assumption that member order follows tag-ID order -- is what to suspect.
         */
        public static final double CELL_OFFSET_SCALE = 1.0;
    }

    // ==========================================================================================
    // 8. BALL COLOUR CLASSIFICATION
    //    POLLEN is yellow, 2.8 in, 0.055 lb. NECTAR is red or blue, 3.6 in, 0.091 lb.
    // ==========================================================================================
    public static final class Colors {
        /** Hue windows in degrees (0-360). TUNE ME: {@code T6_ColorSensorCalibration} prints hue. */
        public static final double POLLEN_HUE_MIN = 35,  POLLEN_HUE_MAX = 85;   // yellow
        public static final double RED_HUE_MIN    = 340, RED_HUE_MAX    = 20;   // wraps through 0
        public static final double BLUE_HUE_MIN   = 190, BLUE_HUE_MAX   = 265;

        /** Below this saturation we call it "no ball / ambient". TUNE ME. */
        public static final double MIN_SATURATION = 0.35;

        /** A ball is present if the sensor's distance reading is under this, in mm. TUNE ME. */
        public static final double BALL_PRESENT_MM = 25.0;

        /** Gain on the colour sensor. Raise it if saturation readings are weak. */
        public static final float SENSOR_GAIN = 12.0f;
    }

    /** Set this before every match, or read it from the OpMode name. */
    public static volatile Alliance alliance = Alliance.BLUE;

    public enum Alliance { RED, BLUE }
}
