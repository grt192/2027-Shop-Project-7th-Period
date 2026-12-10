// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.opmodes;

import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.RobotState;
import static org.wpilib.units.Units.Seconds;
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

    public Command AutonLoop(Robot robot) {
        var swerve = robot.drive;
        var superstructure = robot.superstructure;

        return Command.noRequirements(
            coroutine -> {
                /** from start to station */
                /** tell odometry the robot is sitting at the start of the first path */
                swerve.resetToPathStart(START_TO_STATION);
                coroutine.awaitAll(robot.drive.followPath(START_TO_STATION),
                    superstructure.moveToIntake().withTimeout(Seconds.of(AutonConstants.AUTO_INTAKE_S)));

                /**
                 * loop de loop
                 * intakes, then carries, then goes to shelf, outtakes high, goes to intake then repeats
                 */

                while (true) {
                    coroutine.await(
                        superstructure.intake().withTimeout(Seconds.of(AutonConstants.AUTO_INTAKE_S)));

                    coroutine.awaitAll(
                        robot.drive.followPath(STATION_TO_SHELF),
                        superstructure.carry().withTimeout(Seconds.of(AutonConstants.AUTO_CARRY_S)));

                    coroutine.await(
                        superstructure.outtakeUpper().withTimeout(Seconds.of(AutonConstants.AUTO_OUTTAKE_S)));

                    coroutine.awaitAll(
                        robot.drive.followPath(SHELF_TO_STATION),
                        superstructure.moveToIntake().withTimeout(Seconds.of(AutonConstants.AUTO_INTAKE_S)));
                }
            })
            .named("Auto.StationShelfLoop");
    }
}

