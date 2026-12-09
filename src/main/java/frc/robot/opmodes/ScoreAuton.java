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

  private static final String START_TO_STATION = "StartToHPS";
  private static final String STATION_TO_SHELF = "HPSToShelf";
  private static final String SHELF_TO_STATION = "ShelfToHPS";


   public StationShelfLoopAuto(Robot robot) {
    //load the path files when this opmode is picked, so a missing file shows an error before enabling
    DriveCommands.loadPath(START_TO_STATION);
    DriveCommands.loadPath(STATION_TO_SHELF);
    DriveCommands.loadPath(SHELF_TO_STATION);

    //starts the routine when auto is enabled
    enabled.onTrue(stationShelfLoop(robot));
  }
  
  public ScoreAuton(Robot robot) {
  }

  
}
  



