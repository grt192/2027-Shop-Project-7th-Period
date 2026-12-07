package frc.robot.commands;

import org.wpilib.command3.Command;
import frc.robot.mechanisms.ArmMechanism;
import frc.robot.mechanisms.ShoulderMechanism;
import frc.robot.mechanisms.EndEffectorMechanism;
import frc.robot.Constants;

public class intake {
    public static Command create(ShoulderMechanism shoulder, ArmMechanism arm, EndEffectorMechanism endEffector) {
        return Command.parallel(shoulder.setShoulderAngle(Constants.PresetConstants.SHOULDER_INTAKE_ANGLE), 
        arm.setArmAngle(Constants.PresetConstants.ARM_INTAKE_ANGLE),
        endEffector.intakeBall()).named("Intake");
    }
}