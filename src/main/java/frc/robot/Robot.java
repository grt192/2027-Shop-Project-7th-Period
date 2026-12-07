// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.OpMode;

import org.wpilib.command3.Scheduler;
import org.wpilib.framework.OpModeRobot;

import org.wpilib.command3.button.CommandXboxController;
import frc.robot.mechanisms.ArmMechanism;
import frc.robot.mechanisms.ShoulderMechanism;
import frc.robot.mechanisms.EndEffectorMechanism;
import frc.robot.commands.outtakeLower;
import frc.robot.commands.outtakeUpper;
import frc.robot.commands.intake;
import frc.robot.commands.carry;

public class Robot extends OpModeRobot {
  private final CommandXboxController driverController =
      new CommandXboxController(Constants.OperatorConstants.K_DRIVER_CONTROLLER_PORT);
  
      private final ArmMechanism arm = new ArmMechanism();
      private final ShoulderMechanism shoulder = new ShoulderMechanism();
      private final EndEffectorMechanism endEffector = new EndEffectorMechanism();
    
  public Robot() {}

  private void configureBindings() {
    driverController.a().onTrue(carry.create(shoulder, arm, endEffector));
    driverController.x().onTrue(outtakeLower.create(shoulder, arm, endEffector));
    driverController.y().onTrue(outtakeUpper.create(shoulder, arm, endEffector));
    driverController.b().onTrue(intake.create(shoulder, arm, endEffector));

    /** not sure if this is actually needed lowk but there may be some obscure situation where
     * we need to intake or outtake for some controlled amount of time, maybe to keep the ball in
     * MAYBE REMOVE LATER IF NOT NEEDED, but for now it is here just in case
     */
    driverController.rightBumper().whileTrue(intake.create(shoulder, arm, endEffector));
    driverController.leftBumper().whileTrue(outtakeUpper.create(shoulder, arm, endEffector));
}

  @Override
  public void robotPeriodic() {
    Scheduler.getDefault().run();
  }
}
