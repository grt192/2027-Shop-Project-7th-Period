package frc.robot;

import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.OpMode;

import org.wpilib.command3.Scheduler;
import org.wpilib.framework.OpModeRobot;

import org.wpilib.command3.button.CommandXboxController;
import frc.robot.mechanisms.ArmMechanism;
import frc.robot.mechanisms.ShoulderMechanism;
import frc.robot.mechanisms.EndEffectorMechanism;

public class DefaultTeleOp {
public static void bindControls(CommandXboxController driverController, ShoulderMechanism shoulder, 
ArmMechanism arm, EndEffectorMechanism endEffector) {
    driverController.a().onTrue(carry.create(shoulder, arm, endEffector));
    driverController.x().onTrue(outtakeLower.create(shoulder, arm, endEffector));
        
    driverController.rightBumper().whileTrue(endEffector.intakeBall());
    }
    
}
