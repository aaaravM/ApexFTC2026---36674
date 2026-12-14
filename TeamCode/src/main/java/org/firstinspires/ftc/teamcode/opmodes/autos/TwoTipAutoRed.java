package org.firstinspires.ftc.teamcode.opmodes.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.RobotConstants;

/** {@link TwoTipAuto} on RED: the team's visualizer path exactly as drawn. */
@Autonomous(name = "2-TIP AUTO (Red)", group = "Match", preselectTeleOp = "APEX TeleOp (auto-aim)")
public class TwoTipAutoRed extends TwoTipAuto {
    @Override protected RobotConstants.Alliance alliance() { return RobotConstants.Alliance.RED; }
}
