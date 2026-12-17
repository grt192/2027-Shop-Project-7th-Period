package frc.robot.opmodes;

import org.wpilib.command3.Command;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.opmode.*;

import frc.robot.Robot;
import frc.robot.mechanisms.Superstructure;
import frc.robot.mechanisms.drive.Drive;

@Teleop
public class DefaultTeleOp implements OpMode {
    private CommandGamepad controller;
    private Superstructure superstructure;
    private Drive drive;

    private boolean activeCarryEnabled = false;

    public DefaultTeleOp(Robot robot) {
        controller = robot.driverController;
        superstructure = robot.superstructure;
        drive = robot.drive;

        /** joystick drive only while teleop is selected: left stick = drive, right stick = turn */
        drive.setDefaultCommand(drive.joystickDrive(
            () -> -controller.getLeftY(),
            () -> -controller.getLeftX(),
            () -> -controller.getRightX()));

        superstructure.setDefaultCommand(superstructure.carry(() -> activeCarryEnabled));

        controller.leftTrigger().whileTrue(superstructure.intake());
        controller.rightTrigger().whileTrue(superstructure.outtakeUpper());
        controller.rightBumper().whileTrue(superstructure.outtakeLower());

        controller.leftBumper().onTrue(Command.noRequirements((coroutine) -> {
            activeCarryEnabled = !activeCarryEnabled;
        }).named("teleop.toggleActiveCarry"));

        /** controller.menu().onTrue(drive.resetDriverHeadingCommand()); */
    }
}
