package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.opmodes.tuning.T18_AimShootTest;

/**
 * The 2-player match TeleOp with auto-aim and shoot-on-the-move. It IS T18 (same code, same
 * buttons), listed under the TeleOp menu with a match name so the drive team can find it.
 * Change T18 and this changes with it.
 *
 * GP1 = DRIVER: drive + intake.   GP2 = GUNNER: shooting.
 * Before INIT: turret pointing STRAIGHT FORWARD.
 */
@TeleOp(name = "APEX TeleOp (auto-aim)", group = "Comp")
public class ApexAimTeleOp extends T18_AimShootTest {
}
