// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import org.wpilib.command3.Scheduler;
import org.wpilib.framework.OpModeRobot;

import org.wpilib.command3.button.CommandXboxController;


public class Robot extends OpModeRobot {
  private final CommandXboxController driverController =
      new CommandXboxController(Constants.OperatorConstants.K_DRIVER_CONTROLLER_PORT);
  private final Superstructure m_superstructure = new Superstructure();
  
    public Robot() {
        DefaultTeleOp.bindControls(driverController, m_superstructure);
    }

    @Override
    public void robotPeriodic() {
        Scheduler.getDefault().run();
    }
}
