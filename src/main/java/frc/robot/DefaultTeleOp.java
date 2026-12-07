package frc.robot;

import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;

@Teleop
public class DefaultTeleOp implements OpMode {
    public DefaultTeleOp(Robot robot) {
        robot.driverController.b().onTrue(robot.superstructure.carry());
        robot.driverController.a().whileTrue(robot.superstructure.outtakeLower());
        robot.driverController.y().whileTrue(robot.superstructure.outtakeUpper());
        robot.driverController.x().whileTrue(robot.superstructure.intake());

        /** in case we need to start spinning the wheels while carrying? maybe remove */
        robot.driverController.rightBumper().whileTrue(robot.superstructure.activeCarry());

        robot.driverController.menu().onTrue(robot.drive.resetDriverHeadingCommand());
        robot.driverController.leftBumper().whileTrue(robot.drive.xLockCommand());
    }
}
