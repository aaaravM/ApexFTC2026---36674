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
        // 2026-12-13 (second T24 run, WIDE range, FORWARD). Only STOW and INTAKE are used.
        // Copied 2026-12-18 from origin/anish-experiment 8a923a5: the team ran that version and
        // the flower works with it. The first T24 run (STOW 0.260 / INTAKE 0.630) is out of date.
        /** Folded up / out of the way. (0 deg) */
        public static double STOW_POS     = 0.000;
        /** Down into a FLOWER, about 13 in from the robot's centre. (144 deg) */
        public static double INTAKE_POS   = 0.480;
        /** Spare. (45 deg) */
        public static double HOLD_POS     = 0.150;
        /** Spare. (12 deg) */
        public static double EXTRA_POS    = 0.040;
        /** How far the flower reaches from the robot's centre in INTAKE, inches (8a923a5). */
        public static final double INTAKE_REACH_IN = 13.0;
        /** true = use the servo's full 500-2500 us pulse (about 300 deg on a goBILDA torque servo). */
        public static boolean WIDE_RANGE  = true;
        /** Flip the servo's direction. */
        public static boolean REVERSED    = false;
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
        public static final double STICK_DEADBAND = 0.05;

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
        public static final double HEADING_LOCK_KP = 1.2;
        public static final double HEADING_LOCK_MAX = 0.5;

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
        public static final double LAUNCH_PITCH_DEG = 78.0;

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
        public static final double FLYWHEEL_P = 1.17;   // 0.1 * F
        public static final double FLYWHEEL_I = 0.0;
        public static final double FLYWHEEL_D = 0.0;
        public static final double FLYWHEEL_F = 11.70;  // 32767 / 2800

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
        // 2026-12-11 T22 on the robot: 66 in = 2317 (physics 2342, trim -25) and 74 in = 2335
        // (physics 2510, trim -175). The 65.5 = 2450 point had been deleted in T22 that day.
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

        /** The team's tested shooting speed (ApexTeleOp / Shoot4Auto). Used by T17. */
        public static final double DEFAULT_RPM = 2350.0;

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
        public static final double MAX_FLYWHEEL_RPM = 2627.0;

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
        public static final double DIP_RPM = 150;

        /** Rapid fire: the wheel must recover to within this of target before the next dip counts. */
        public static final double REARM_RPM = 60;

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
        // TRUE (= ACCURATE) as of 2026-12-15, asked for directly: "when it shoots then both in too
        // small of a wait time the second one misses, with a little more wait time it should make
        // every 2 ball. same for 3 and 4." This gates each ball until the wheel is back within
        // RESUME_RPM of target, capped at RECOVER_MAX_MS, which IS that extra wait.
        //
        // FAST was the default from 2026-12-09, back when ACCURATE "was not that good" -- but at
        // that time the turret parked ~6 deg off and the RPM was pinned flat below 66 in, so the
        // longer wait only gave a wrong aim more time. Both are fixed now. L3 still toggles it,
        // and T22's BURST setting flips it live if FAST turns out better after all.
        // TRUE (ACCURATE). Set, reverted, and now set again -- on evidence rather than a hunch.
        // The team reported it twice independently: "it shoots one then while its still firing
        // it moves", then later "its shooting them too quick together, not like before where
        // there was more of a delay", and "sometimes the first one overshoots sometimes the
        // last one undershoots". That last one is the tell: a miss that depends on WHICH BALL
        // of the burst it is cannot come from the aim, the offset or the turret -- only the wheel.
        //
        // Simulated with DIP_RPM = 150 per ball against a 300 ms FAST feed: ball 1 leaves at
        // target and each later ball leaves slower, spreading 90-270 rpm across the volley
        // depending on how fast the wheel climbs, against a 54 rpm scoring window at 70 in.
        // Waiting collapses that to RESUME_RPM = 40, inside the window.
        public static boolean WAIT_FOR_RECOVERY = true;

        /**
         * TeleOp transfer button power when the INTAKE IS OFF, 0..1. Not final: T20 changes it.
         */
        public static double TRANSFER_CLICK_POWER = 1.0;

        /**
         * Transfer power while the INTAKE IS RUNNING, 0..1 (0.30 = 30%). Keeps balls moving up
         * gently instead of slamming them into the flywheel. Not final: tune it in T20.
         */
        public static double TRANSFER_WITH_INTAKE_POWER = 0.40;   // team picked 40% in T20, 2026-12-09
        public static final double PAUSE_RPM = 80;
        public static final double RESUME_RPM = 40;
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

        /**
         * Turret rate at full power, rad/s. <b>MEASURE THIS with T16</b> -- every gain below is
         * expressed against it, and the turret has no encoder: its angle is worked out from this
         * rate, so a wrong value means a wrong angle.
         *
         * <p>2026-12-08: T16 Stage 2, a 0.25 s full-power burst turned the turret 90 deg =
         * 360 deg/s = 6.28 rad/s (was the 2.8 nameplate guess). 90 is also T16's starting value:
         * if the turret's aim drifts, re-measure the burst angle carefully.
         */
        public static final double RATE_AT_FULL_RAD_S = 6.28;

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
        public static double KP_RATE = 2.5;

        /** Fastest the turret is asked to turn while AIMING (deg/s 90, as in TurretAutoAim). */
        // 2026-12-18: 90 -> 75 deg/s. THIS IS WHY THE TURRET HUNTED ON T22.
        //
        // rateToPower(90 deg/s) = KS + (1-KS)*(90/360) = 0.385. So while MAX_POWER was 0.35 the aim
        // was CLIPPED to 0.35, i.e. powerToRate(0.35) = 74.6 deg/s -- the power cap was silently
        // acting as the aim's rate limiter, and nobody knew. Raise the cap to 0.40 and 0.385 passes,
        // so the aim jumps to the full 90 deg/s.
        //
        // 90 deg/s is exactly the speed this file already records as unusable, ten lines down:
        //     FULL_SCAN_RATE_RAD_S = Math.toRadians(45);   // 90 smeared the tags: never locked
        // The camera rides the turret at about 16 fps, so at 90 deg/s each frame smears ~6 deg of
        // rotation and the solve drops out. The turret then loses the estimate, waits
        // SCAN_DELAY_SEC, and sweeps away looking for it -- "it found the hive and then just moved
        // away, found moved away, found moved away".
        //
        // Setting the aim rate explicitly at 75 needs 0.351 power, which passes under any cap at or
        // above 0.36. So the aim speed is now a CAMERA constraint stated once, and MAX_POWER goes
        // back to being only a torque limit -- the two were tangled, which is why 0.35 "worked" for
        // a reason nobody could name.
        public static final double AIM_MAX_RATE_RAD_S = Math.toRadians(75);

        /**
         * Hysteresis: the turret stops once within {@link #TOLERANCE_RAD} and only moves again past
         * this. Kills twitching on camera noise. 3 deg, as TurretAutoAim's angle hold used.
         */
        public static double RESUME_RAD = Math.toRadians(3.0);   // not final: T23 tunes it

        /** Most the servo power may RISE per loop (smooth starts). Slowing down is instant. */
        public static final double RAMP_PER_LOOP = 0.08;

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
        // 2026-12-13: 0.129 -> 0.180, from simulation against the team's OWN measurements.
        //
        // KS is the smallest power that breaks stiction, and it is the floor of every commanded
        // power: rateToPower returns KS + (1-KS)*frac. At 0.129 that floor is BELOW the breakaway
        // this robot actually has. The team timed eight ramps and got .153 .149 .163 .159 .173
        // .149 .172 .144 -- mean 0.158, max 0.173. So as the aim error shrinks and frac goes to
        // zero, the commanded power decays toward 0.129 and the turret simply STOPS MOVING while
        // still pointing several degrees off.
        //
        // Simulated against the real servo (breakaway 0.158, 3.21 rad/s at full power, 45 ms lag,
        // 30 fps camera at 90 ms latency), the turret parks at:
        //     KS 0.129 -> 6.3 deg off = 7.8 in at 71 in, and NEVER reports on-target
        //     KS 0.150 -> 2.1 deg      KS 0.165 -> 1.5 deg      KS 0.180 -> 0.9 deg
        // 7.8 in against an 8.2 in half-window is exactly the "one ball goes in" the team saw,
        // and "never reports on-target" is why they were firing with L2+R2 to skip the aim check.
        //
        // WHY ABOVE THE MEASURED MAX. Swept with the code at 0.180 and the REAL breakaway varied
        // over 0.144-0.185 across six aiming scenarios, worst miss is 4.5 in and mean 1.5 in. At
        // 0.173 the worst is 7.4 in. The costs are asymmetric: too high only makes the turret
        // creep slightly faster near target, bounded by the 1.5/3.0 deg hysteresis and by
        // MIN_RATE_RAD_S zeroing anything under 0.8 deg of error -- while too low is a dead zone
        // and a turret that never says READY. Stiction also rises when cold, loaded or on a flat
        // battery, so the top of the measured range plus a little is the right side to miss on.
        // NOT final: T22 tunes it on the robot. Paste the result back here.
        public static double KS = 0.180;

        

        /**
         * Hold the aim and the RPM still for a whole volley instead of re-solving between balls.
         *
         * <p>TRUE as of 2026-12-15, on the team's own evidence: "when i press fire it shoots one
         * then while its still firing it moves and it misses the others", with the hit rate falling
         * off a cliff per extra ball -- 1 ball 100%, 2 balls 75%, 3 balls 50%, 4 balls 25%. That is
         * the turret re-solving between balls, which is exactly what this stops.
         *
         * <p>It was off until now because the freeze used to be a silent no-op (it set the commanded
         * angle, which the turret ignores while the camera is fresh), so every earlier field test
         * ran without it and switching it on was an unproven change to code that scored. The
         * symptom report is the baseline that was missing. See {@link AimController#setAimLocked}.
         */
        public static boolean FREEZE_AIM_DURING_VOLLEY = false;   // 2026-12-15 REVERTED: see below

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
        public static double TOLERANCE_RAD = Math.toRadians(1.5);   // not final: T23 tunes it

        /**
         * Output clamp. <b>0.3 is the bring-up value and it is deliberate</b> -- the accepted
         * order for a vision turret is: soft limits, then the friction floor, then KP with no
         * derivative at reduced power, then confirm direction, and only then raise the ceiling.
         * Raise toward 0.85 once it tracks without oscillating.
         *
         * <p>Not final: T18 changes it live (GP2 Back = turret tune page). The live value is lost
         * when the app restarts -- write the number you like here.
         */
        // 2026-12-13: 0.30 -> 0.35. With KS at 0.180 this is worth 6.0 -> 4.5 in of worst-case
        // miss across the same sweep, almost all of it on the hardest case (a 90 deg/s chassis
        // turn). 0.40 and above buy nothing further (4.3 in), so this is the whole of the gain
        // for the smallest step away from what already scored.
        /**
         * THE turret power cap. One number, used by the match TeleOp, by T22 and by the autos.
         *
         * <p>It exists because T22 was resetting MAX_POWER to 0.35 while APEX TeleOp 2.0 ran 0.40:
         * every number tuned in T22 was tuned against a turret that moved differently from the one
         * that plays the match. Tuning against the wrong turret is worse than not tuning.
         *
         * <p>Change it HERE and everything changes together. Nothing should hard-code a cap again.
         */
        public static final double MATCH_MAX_POWER = 0.40;

        public static double MAX_POWER = MATCH_MAX_POWER;

        /**
         * AIM OFFSET by distance, measured with T23: {camera-to-tags inches, degrees}. + = aim more
         * LEFT. Fixes a shooter that does not point exactly where the camera points (the muzzle
         * sits beside the lens, the ball curves, the mount is a bit twisted). Between points it is a
         * straight line; past the ends it stays at the end value, so ONE point = the same offset
         * everywhere. Empty = no offset. T23 prints the line to paste here.
         */
        /**
         * Measured aim offset, {distance in, degrees}. MEASURED ON THE FIELD 2026-12-15.
         *
         * <p>The team shot from both sides and found the best offset was -2.0 deg on one side and
         * -2.5 on the other, and asked for the middle: -2.25. With a single point AimOffsetTable
         * clamps, so this is a FLAT -2.25 deg at every distance -- which is what was wanted.
         *
         * <p>Known limit: one flat number cannot fix a LEFT/RIGHT asymmetry, and the team still
         * reports the right side shooting worse than the left. That asymmetry is most likely the
         * tag-to-CELL offset that HiveTracker never applies (Hive.CELL_OFFSET_FORWARD_IN is used
         * only by LimelightHiveTracker), whose sideways part grows as sin(angle off-centre) and so
         * pushes opposite ways on the two sides. -2.25 is the best single compromise, not a fix.
         */
        /**
         * Measured aim offset, {distance in, degrees}. MEASURED 2026-12-15 with a HEALTHY Pinpoint
         * (every earlier aim number was taken while the odometry I2C was faulting, and is void).
         *
         * <p>Three positions, dialled in T23 until the balls went in the middle:
         * <pre>
         *   square on     0      (needed nothing at all)
         *   right corner -2.25   (-2.0 and -2.5 both scored; this is the middle)
         *   left corner  -2.5
         * </pre>
         * The team's own conclusion was "-2.5 works everywhere", so this is a FLAT -2.5 -- one
         * point, which AimOffsetTable clamps to every distance.
         *
         * <p>Worth recording because it killed a theory: a tag-to-CELL parallax error would push
         * OPPOSITE ways on the two sides. Both corners wanting the same sign, with zero in the
         * middle, is not that. Whatever this is, it grows with |angle| rather than with angle, so
         * do not "fix" it with geometry without new evidence.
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
        /**
         * Extra aim offset per degree of |yaw| round the HIVE face, DEGREES PER DEGREE.
         *
         * <p>Fitted to the team's four field measurements of 2026-12-15, which a single constant
         * cannot satisfy:
         * <pre>
         *   square on            0      (needed nothing)
         *   right corner        -2.25
         *   left corner         -2.5
         *   past the corner     -2.5 was not enough -- every ball hit the left side
         * </pre>
         * -0.0714 puts a typical ~35 deg corner at -2.5, which is what they measured, and keeps
         * zero square on, which is also what they measured. It is therefore a NO-OP at both places
         * already known to work and only adds correction further out, where the misses are.
         *
         * <p>|yaw| because both corners wanted the SAME sign. A tag-to-CELL parallax error would
         * flip sign between them, so this is not that. The physical cause is still unidentified.
         *
         * <p>Set to 0 to go back to a flat {@link Shoot#AIM_OFFSET_TABLE}.
         */
        public static double AIM_OFFSET_PER_ABS_YAW = -0.0714;

        /** Ceiling on the angle term, degrees, so a bad yaw reading cannot throw the aim away. */
        public static double AIM_OFFSET_ANGLE_MAX_DEG = 5.0;

        public static double FLIP_MAX_POWER = 0.6;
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

        /**
         * Draw the camera picture on the Driver Station. DEFAULT FALSE -- it is not free.
         *
         * <p>The team measured 16 fps. At 16 fps a frame lands every 62 ms, and with pipeline
         * latency on top the turret is working from a picture roughly 100-150 ms old: it is blind
         * for most of every correction. That alone explains a turret that cannot settle.
         *
         * <p>16 fps is not the camera's fault -- this board does 120 fps in MJPEG at 1280x720. It
         * is the Control Hub: per frame it must decode a 1280x720 JPEG and then search it for
         * tags, and the live preview adds a third job, rendering and streaming every frame to the
         * Driver Station. Nobody looks at that preview while shooting.
         *
         * <p>Legal either way -- there is no rule about camera resolution or frame rate, this is
         * pure software. Turn it back on in T4 when you need to aim the camera.
         */
        public static boolean LIVE_VIEW = false;

        /**
         * AprilTag decimation: the tag search runs on about WIDTH/DECIMATION pixels across.
         *
         * <p>Adjustable LIVE in T22 (setting "DECIMATE"), because the right value is whatever the
         * fps readout says and that beats guessing. Search sizes at 1280x720, with detection range
         * scaling roughly as the search width:
         *
         * <pre>
         *   2 -> 640x360   2.25x the work of 3,  1.50x the range
         *   3 -> 427x240   the shipped setting
         *   4 -> 320x180   0.56x the work,       0.75x the range
         *   5 -> 256x144   0.36x the work,       0.60x the range
         * </pre>
         *
         * <p>Decimation only cheapens the SEARCH half. The DECODE half is fixed by WIDTH x HEIGHT,
         * so if raising this stops helping, decode is what is left -- and the smaller camera modes
         * are all 4:3 crops of a 16:10 sensor, which would narrow the field of view and cost the
         * turret its ability to find tags. Measure before trading that away.
         *
         * <p>Corner refinement always runs at full resolution, so this costs detection RANGE, not
         * range ACCURACY.
         */
        // 4, the team's choice. Their measurements: 16 fps at decimation 3, 30 fps at 5.
        //
        // Solving 1/(decode + search) for that pair: DECODE is about 17 ms and the search at
        // decimation 3 about 46 ms. So decode alone caps 1280x720 at roughly 59 fps however high
        // this goes, and decimation 4 should land near 23 fps -- better than 16, with more
        // detection range than 5 keeps. If 23 is not enough the next lever is resolution, and
        // that one costs field of view.
        // 3, MEASURED on the robot 2026-12-14. The team compared how much of the tag cluster is
        // actually found: decimation 4 gave 50-75%, decimation 3 gave 75-100%.
        //
        // THAT MATTERS MORE THAN THE FRAME RATE. A CELL's pose is solved from the member tags that
        // happen to be visible. The BEARING -- which direction it is, what the turret aims with --
        // only needs their centre and survives a partial view, which is why the robot still put
        // all four in at 50%. The YAW -- how far round the face you are standing -- needs the
        // perspective between tags that are far apart, and at 50% it was reading +8 deg while the
        // robot was square on. Shots would then be filed under the wrong angle band in the table.
        //
        // The fps cost is small (29 -> 25 at the team's measurement, with the loop at 13 ms, so
        // the camera is still comfortably ahead of the control loop). A correct angle is worth it.
        public static double DECIMATION = 4;   // team, 2026-12-18. T22 'DECIMATE' changes it live.

        /**
         * Subtracted from the tag's reported yaw, degrees. The angle-sweep zero.
         *
         * <p>Measured by the team 2026-12-14: standing at a true 10 deg the camera read 13, and
         * square on to the CELL (a true 0) it read 3. Same +3 both times, so it is a fixed bias --
         * a camera mounted a few degrees off square on the turret ring -- not noise.
         *
         * <p>Tunable live in T22 as "YAW ZERO": park square on to the HIVE's metal frame and
         * adjust until ANGLE reads 0.
         */
        public static double YAW_OFFSET_DEG = 3.0;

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
        // NOT final: tunable live in T22, and worth tuning. A CELL's pose is solved from the
        // member tags that happen to be visible, so at 25% the aim point comes from a QUARTER of
        // the cluster -- a different, and sideways-biased, estimate than the full set gives. If
        // the aim jumps between two places while the robot stands still, watch "cluster NN%" on
        // the SHOOT page: if it is flicking between (say) 25 and 75, that is the cause, and
        // raising this throws away the weak sightings.
        public static int MIN_PERCENT_CLUSTER_FOUND = 25;

        /**
         * After this long with no sighting we stop trusting the dead-reckoned target estimate.
         * Within this window, odometry carries the aim through the gap.
         */
        public static final double MAX_ESTIMATE_AGE_SEC = 1.5;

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
        // 2026-12-18: was (22.7, 88.2), which was REFUTED. Traced to BasicCompAuto.java:
        //     shootHighCtrl = p.of(15.0, 105.0, 0);   // control point (was 22.7, 88.2: HIVE)
        // It was a Bezier CONTROL POINT somebody had labelled "HIVE" -- not a place anything sits.
        // Replaced with the centre of the field, which IS published: Competition Manual 9.6 p.69,
        // "The HIVE Structure is located in the center of the FIELD". Two HIVES straddle the centre
        // (red audience-left, blue audience-right), so the centre is a few inches off either one --
        // which is fine, because this only centres the turret's search sweep and that sweep covers
        // 45 degrees either side. It is also symmetric, so it is equally right for both alliances,
        // which the old value was not.
        public static final double NOMINAL_FIELD_X = 72.0;
        public static final double NOMINAL_FIELD_Y = 72.0;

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
