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
    enabled.onTrue(AlternateScore(robot));
  }

  private Command AlternateScore(Robot robot) {
    var swerve = robot.drive;
    var superstructure = robot.superstructure; 

    return Command.noRequirements(coroutine -> {
          swerve.setPose(DriveCommands.flipForAlliance(START_POSE)); //START_POSE is the blue side spot
          coroutine.awaitAll(
              DriveCommands.driveToPose(swerve, () -> HUMAN_STATION_POSE, "Auto.ToHumanStation"),
              superstructure.goToHumanIntake());
          coroutine.await(superstructure.intake().withTimeout(Seconds.of(AutonConstants.AUTO_INTAKE_S)));

          coroutine.awaitAll(
              superstructure.driveToPose(swerve, () -> HIGH_SHELF_POSE, "Auto.ToHighShelf"),

          /** aternating the outtake pattern */ 
          coroutine.await(robot.superstructure.alternatingSwing().withTimeout(Seconds.of(AutonConstants.AUTO_OUTTAKE_S)));

        })
        .named("Auto.IntakeScore");
  }
}
  



