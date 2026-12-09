package frc.robot.opmodes;

import org.wpilib.opmode.*;

import frc.robot.Robot;

@Teleop
public class DefaultTeleOp implements OpMode {
    public DefaultTeleOp(Robot robot) {
        /** joystick drive only while teleop is selected: left stick = drive, right stick = turn */
        robot.drive.setDefaultCommand(robot.drive.joystickDrive(
            () -> -robot.driverController.getLeftY(),
            () -> -robot.driverController.getLeftX(),
            () -> -robot.driverController.getRightX()));

        robot.driverController.b().onTrue(robot.superstructure.carry());
        robot.driverController.a().whileTrue(robot.superstructure.outtakeLower());
        robot.driverController.y().whileTrue(robot.superstructure.outtakeUpper());
        robot.driverController.x().whileTrue(robot.superstructure.intake());

        /** in case we need to start spinning the wheels while carrying? maybe remove */
        robot.driverController.rightBumper().whileTrue(robot.superstructure.intake());
        robot.driverController.rightBumper().whileTrue(robot.superstructure.activeCarry());

        robot.driverController.menu().onTrue(robot.drive.resetDriverHeadingCommand());
        robot.driverController.leftBumper().whileTrue(robot.drive.xLockCommand());
    }
}
