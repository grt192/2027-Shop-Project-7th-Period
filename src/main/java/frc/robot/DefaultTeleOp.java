package frc.robot;

import org.wpilib.opmode.*;

@Teleop
public class DefaultTeleOp implements OpMode {
    public DefaultTeleOp(Robot robot) {

        robot.driverController.b().onTrue(robot.superstructure.carry());
        robot.driverController.rightBumper().whileTrue(robot.superstructure.outtakeLower());
        robot.driverController.leftBumper().whileTrue(robot.superstructure.outtakeUpper());
        robot.driverController.x().whileTrue(robot.superstructure.intake());

    }
}