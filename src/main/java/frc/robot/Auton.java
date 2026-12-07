// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static org.wpilib.units.Units.Seconds;

import frc.robot.commands.PathPlannerAutos;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.OpMode;

@Autonomous(name = "One Piece")
public class Auton implements OpMode {
    private final Trigger enabled = new Trigger(RobotState::isEnabled);

    public Auton(Robot robot) {
        PathPlannerAutos.registerNamedCommand(
            "SimScoreUpper",
            () -> robot.superstructure.outtakeUpper().withTimeout(Seconds.of(1.5)));
        enabled.onTrue(PathPlannerAutos.load(robot.drive, "OnePiece"));
    }
}
