package org.firstinspires.ftc.teamcode.opmodes.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.RobotConstants;

/**
 * {@link TwoTipAuto} on BLUE: the red path rotated 180 deg about the field centre
 * ((x, y) -> (144 - x, 144 - y), heading + 180), because the BIOBUZZ field is point-symmetric.
 * This is DERIVED, not driven: run it on a practice field before a match.
 */
@Autonomous(name = "2-TIP AUTO (Blue)", group = "Match", preselectTeleOp = "APEX TeleOp (auto-aim)")
public class TwoTipAutoBlue extends TwoTipAuto {
    @Override protected RobotConstants.Alliance alliance() { return RobotConstants.Alliance.BLUE; }
}
