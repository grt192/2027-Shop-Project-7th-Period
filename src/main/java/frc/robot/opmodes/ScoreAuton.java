// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.opmodes;

import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.OpMode;

import frc.robot.Robot;
import frc.robot.constants.AutonConstants;

@Autonomous

public class ScoreAuton implements OpMode {
  private final Trigger enabled = new Trigger(RobotState::isEnabled);

  public ScoreAuton(Robot robot) {
  }

  
}
  



