package frc.robot;

import org.wpilib.command3.button.CommandXboxController;

public class DefaultTeleOp {
    public static void bindControls(
            CommandXboxController driverController,
            Superstructure superstructure) {

        driverController.b().onTrue(superstructure.carry());
        driverController.a().whileTrue(superstructure.outtakeLower());
        driverController.y().whileTrue(superstructure.outtakeUpper());
        driverController.x().whileTrue(superstructure.intake());

        /** in case we need to start spinning the wheels while carrying? maybe remove */
        driverController.rightBumper().whileTrue(superstructure.intake());
    }
}