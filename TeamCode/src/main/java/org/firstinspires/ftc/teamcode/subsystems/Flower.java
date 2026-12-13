package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.teamcode.RobotConstants;

/**
 * Flower intake: torque servo "flower" (POSITION mode) on Control Hub servo port 0.
 * Positions come from {@link RobotConstants.Flower}, found with T24 Flower Intake Test.
 *
 * <p>Nothing moves until a spot is commanded, so building this during INIT is safe. If the
 * servo is not in the robot config (or is configured as Continuous Rotation), this does nothing.
 */
public class Flower {

    public enum Spot { STOW, INTAKE, HOLD }

    private final Servo servo;
    private Spot spot = null;

    public Flower(HardwareMap hardwareMap) {
        servo = hardwareMap.tryGet(Servo.class, RobotConstants.Names.FLOWER);
        if (servo == null) return;
        if (servo instanceof ServoImplEx) {
            ((ServoImplEx) servo).setPwmRange(RobotConstants.Flower.WIDE_RANGE
                    ? new PwmControl.PwmRange(500, 2500)
                    : new PwmControl.PwmRange(600, 2400));
        }
        servo.setDirection(RobotConstants.Flower.REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
    }

    public boolean isPresent() { return servo != null; }

    public void stow()   { goTo(Spot.STOW); }
    public void intake() { goTo(Spot.INTAKE); }
    public void hold()   { goTo(Spot.HOLD); }

    public void goTo(Spot s) {
        spot = s;
        if (servo == null) return;
        switch (s) {
            case INTAKE: servo.setPosition(RobotConstants.Flower.INTAKE_POS); break;
            case HOLD:   servo.setPosition(RobotConstants.Flower.HOLD_POS); break;
            default:     servo.setPosition(RobotConstants.Flower.STOW_POS); break;
        }
    }

    /** "STOW", "INTAKE", "HOLD", "not commanded" or "missing". */
    public String status() {
        if (servo == null) return "missing (no 'flower' Servo in config)";
        return spot == null ? "not commanded" : spot.name();
    }
}
