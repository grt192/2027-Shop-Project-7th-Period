// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.opmodes;

import java.util.Optional;

import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.OpMode;

import frc.robot.Robot;
import frc.robot.constants.AutonConstants;
import frc.robot.mechanisms.drive.Drive;

@Autonomous

public class ScoreAuton implements OpMode {
  private final Trigger enabled = new Trigger(RobotState::isEnabled);

  private static final String START_TO_STATION = "StartToHPS";
  private static final String STATION_TO_SHELF = "HPSToShelf";
  private static final String SHELF_TO_STATION = "ShelfToHPS";


   public ScoreAuton(Robot robot) {
      Drive.loadPath(START_TO_STATION);
      Drive.loadPath(STATION_TO_SHELF);
      Drive.loadPath(SHELF_TO_STATION);

    enabled.onTrue(AutonLoop(robot));
  }

  public AutonLoop(Robot robot) {
    var swerve = robot.drive;
    var superstructure = robot.superstructure; 

    return coroutine -> {

          return Command.noRequirements(
            coroutine -> {
              
              /** from start to station */
              var startPath = Drive.loadPath(START_TO_STATION);
              coroutine.awaitAll(
                  drive.followPath(START_TO_STATION),
                  superstructure.goToHumanIntake());

              // Loop until autonomous ends or the command is canceled
              while (true) {
                coroutine.await(
                    superstructure.intake().withTimeout(Seconds.of(AUTO_INTAKE_SECONDS)));

                coroutine.awaitAll(
                    drive.followPath(STATION_TO_SHELF),
                    superstructure.goToHighShelf());

                coroutine.await(
                    superstructure.outtake().withTimeout(Seconds.of(AUTO_OUTTAKE_SECONDS)));

                coroutine.awaitAll(
                    drive.followPath(SHELF_TO_STATION),
                    superstructure.goToHumanIntake());
              }
            })
        .named("Auto.StationShelfLoop");
  }
  }
}
  



