package frc.robot.commands;

import org.wpilib.command3.Command;
import frc.robot.mechanisms.ArmMechanism;
import frc.robot.mechanisms.EndEffectorMechanism;
import frc.robot.mechanisms.ShoulderMechanism;
import frc.robot.Constants;

public class outtakeUpper {
   public static Command create(ShoulderMechanism shoulder, ArmMechanism arm, EndEffectorMechanism endEffector) {
        return Command.parallel(shoulder.setShoulderAngle(Constants.PresetConstants.SHOULDER_HIGH_OUTTAKE_ANGLE), 
        arm.setArmAngle(Constants.PresetConstants.ARM_HIGH_OUTTAKE_ANGLE),
        endEffector.outtakeBall()).named("Outtake Upper");
    }
}
