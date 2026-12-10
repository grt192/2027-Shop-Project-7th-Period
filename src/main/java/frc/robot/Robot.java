// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.SignalLogger;

import frc.robot.constants.Constants;
import frc.robot.constants.DriveConstants;
import frc.robot.constants.RobotConstants;
import frc.robot.constants.VisionConstants;
import frc.robot.mechanisms.Superstructure;
import frc.robot.mechanisms.drive.Drive;
import frc.robot.mechanisms.drive.GyroIO;
import frc.robot.mechanisms.drive.GyroIOPigeon2;
import frc.robot.mechanisms.drive.ModuleIO;
import frc.robot.mechanisms.drive.ModuleIOTalonFX;
import frc.robot.mechanisms.vision.Vision;
import frc.robot.mechanisms.vision.VisionCamera;
import frc.robot.mechanisms.vision.VisionIO;
import frc.robot.mechanisms.vision.VisionIOPhoton;
import frc.utils.LoggedTracer;
import frc.utils.PhoenixUtil;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.littletonrobotics.junction.wpilog.WPILOGWriter.AdvantageScopeOpenBehavior;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.system.Timer;

public class Robot extends LoggedOpModeRobot {
    public final CommandXboxController driverController = new CommandXboxController(
            Constants.OperatorConstants.K_DRIVER_CONTROLLER_PORT);
    public final Superstructure superstructure;
    public final Drive drive;
    public final Vision vision;

    public Robot() {
        // BUILDCONSTANTS IS GENERATED DURING BUILD
        // IF THIS IS THROWING AN ERROR JUST BUILD
        Logger.recordMetadata("BuildType", RobotConstants.CURRENT_MODE.toString());
        Logger.recordMetadata("ProjectName", BuildConstants.MAVEN_NAME);
        Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
        Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
        Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
        Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);
        Logger.recordMetadata(
                "GitDirty",
                switch (BuildConstants.DIRTY) {
                    case 0 -> "All changes committed";
                    case 1 -> "Uncommitted changes";
                    default -> "Unknown";
                });

        switch (RobotConstants.CURRENT_MODE) {
            case REAL -> {
                Logger.addDataReceiver(new WPILOGWriter());
                Logger.addDataReceiver(new NT4Publisher());
            }
            case SIM -> Logger.addDataReceiver(new NT4Publisher());
            case REPLAY -> {
                setUseTiming(false);
                String logPath = LogFileUtil.findReplayLog();
                Logger.setReplaySource(new WPILOGReader(logPath));
                Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_replayed"),
                        AdvantageScopeOpenBehavior.AUTO));
            }
        }

        Logger.start();
        SignalLogger.enableAutoLogging(false);

        superstructure = new Superstructure();

        switch (RobotConstants.CURRENT_MODE) {
            case REAL -> {
                drive = new Drive(
                        new GyroIOPigeon2(),
                        new ModuleIOTalonFX(DriveConstants.MODULE_CONFIGS[0]),
                        new ModuleIOTalonFX(DriveConstants.MODULE_CONFIGS[1]),
                        new ModuleIOTalonFX(DriveConstants.MODULE_CONFIGS[2]),
                        new ModuleIOTalonFX(DriveConstants.MODULE_CONFIGS[3]));
                vision = createVision(
                        new VisionIOPhoton(VisionConstants.CAMERA_CONFIG_1),
                        new VisionIOPhoton(VisionConstants.CAMERA_CONFIG_2),
                        new VisionIOPhoton(VisionConstants.CAMERA_CONFIG_3));
            }
            default -> {
                drive = new Drive(
                        new GyroIO() {
                        },
                        new ModuleIO() {
                        },
                        new ModuleIO() {
                        },
                        new ModuleIO() {
                        },
                        new ModuleIO() {
                        });
                vision = createVision(new VisionIO() {
                }, new VisionIO() {
                }, new VisionIO() {
                });
            }
        }
        drive.setPoseResetListener(pose -> vision.resetHeading(Timer.getTimestamp(), pose.getRotation()));

        superstructure.setDefaultCommand(superstructure.carry());
        // stand still unless an opmode says otherwise (joystick drive is set in
        // DefaultTeleOp)
        drive.setDefaultCommand(drive.stopCommand());
    }

    private Vision createVision(VisionIO io1, VisionIO io2, VisionIO io3) {
        return new Vision(
                drive::addVisionMeasurement,
                drive::getRotation,
                new VisionCamera(io1, VisionConstants.CAMERA_CONFIG_1),
                new VisionCamera(io2, VisionConstants.CAMERA_CONFIG_2),
                new VisionCamera(io3, VisionConstants.CAMERA_CONFIG_3));
    }

    @Override
    public void robotPeriodic() {
        LoggedTracer.reset();

        PhoenixUtil.refreshAllStatusSignals();
        LoggedTracer.record("PhoenixRefresh");

        Scheduler.getDefault().run();
        LoggedTracer.record("Commands");
    }
}
