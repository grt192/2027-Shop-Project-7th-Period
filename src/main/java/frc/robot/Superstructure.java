package frc.robot;

import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Command;

import frc.robot.mechanisms.ArmMechanism;
import frc.robot.mechanisms.ShoulderMechanism;
import frc.robot.mechanisms.EndEffectorMechanism;

public class Superstructure implements Mechanism {
    private final ShoulderMechanism shoulder = new ShoulderMechanism();
    private final ArmMechanism arm = new ArmMechanism();
    private final EndEffectorMechanism endEffector = new EndEffectorMechanism();

    public Command carry() {
        return Command.parallel(shoulder.setShoulderAngle(Constants.PresetConstants.SHOULDER_CARRY_ANGLE), 
        arm.setArmAngle(Constants.PresetConstants.ARM_CARRY_ANGLE),
        endEffector.carryBall()).named("Carry");
    }

    public Command intake() {
        return Command.parallel(shoulder.setShoulderAngle(Constants.PresetConstants.SHOULDER_INTAKE_ANGLE), 
        arm.setArmAngle(Constants.PresetConstants.ARM_INTAKE_ANGLE),
        endEffector.intakeBall()).named("Intake");
    }

    public Command outtakeUpper() {
        return Command.parallel(shoulder.setShoulderAngle(Constants.PresetConstants.SHOULDER_HIGH_OUTTAKE_ANGLE), 
        arm.setArmAngle(Constants.PresetConstants.ARM_HIGH_OUTTAKE_ANGLE),
        endEffector.outtakeBall()).named("Outtake Upper");
    }
    
    public Command outtakeLower() {
        return Command.parallel(shoulder.setShoulderAngle(Constants.PresetConstants.SHOULDER_LOW_OUTTAKE_ANGLE), 
        arm.setArmAngle(Constants.PresetConstants.ARM_LOW_OUTTAKE_ANGLE),
        endEffector.outtakeBall()).named("Outtake Lower");
    }
}


