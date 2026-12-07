package frc.robot.constants;

import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.PathConstraints;
import frc.utils.PIDConstants;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.system.DCMotor;

public final class DriveConstants {
    private DriveConstants() {}

    public static final double STATUS_FREQUENCY_HZ = 100.0;
    public static final double LOOP_PERIOD_SECS = 0.02;

    public static final double TRACK_WIDTH_X_METERS = 0.579756;
    public static final double TRACK_WIDTH_Y_METERS = 0.579756;
    public static final double DRIVE_BASE_RADIUS_METERS = Math.hypot(TRACK_WIDTH_X_METERS / 2.0, TRACK_WIDTH_Y_METERS / 2.0);
    public static final double WHEEL_RADIUS_METERS = 0.051;
    public static final double WHEEL_CIRCUMFERENCE_METERS = 2.0 * Math.PI * WHEEL_RADIUS_METERS;

    public static final double MAX_LINEAR_SPEED_MPS = 3.87;
    public static final double MAX_ANGULAR_SPEED_RAD_PER_SEC = MAX_LINEAR_SPEED_MPS / DRIVE_BASE_RADIUS_METERS;

    public static final double JOYSTICK_DEADBAND = 0.1;
    public static final double X_LOCK_DELAY_SECS = 3.0;

    public static final Translation2d[] MODULE_TRANSLATIONS = {
        new Translation2d(TRACK_WIDTH_X_METERS / 2.0, TRACK_WIDTH_Y_METERS / 2.0),
        new Translation2d(TRACK_WIDTH_X_METERS / 2.0, -TRACK_WIDTH_Y_METERS / 2.0),
        new Translation2d(-TRACK_WIDTH_X_METERS / 2.0, TRACK_WIDTH_Y_METERS / 2.0),
        new Translation2d(-TRACK_WIDTH_X_METERS / 2.0, -TRACK_WIDTH_Y_METERS / 2.0)
    };

    public static final class Drive {
        public static final double GEAR_REDUCTION = 8.25;

        public static final double SUPPLY_CURRENT_LIMIT_AMPS = 70.0;
        public static final double STATOR_CURRENT_LIMIT_AMPS = 200.0;
        public static final double PEAK_TORQUE_CURRENT_AMPS = 120.0;

        public static final PIDConstants DEFAULT_PID = PIDConstants.ZERO.withKP(9.5).withKD(0.1).withKS(0.5).withKV(0.12);
    }

    public static final class Steer {
        public static final double GEAR_REDUCTION = 160.0 / 7.0;

        public static final double SUPPLY_CURRENT_LIMIT_AMPS = 30.0;
        public static final double STATOR_CURRENT_LIMIT_AMPS = 50.0;
        public static final double PEAK_TORQUE_CURRENT_AMPS = 40.0;

        public static final PIDConstants DEFAULT_PID = PIDConstants.ZERO.withKP(190.0).withKD(7.0).withKS(1.0);
    }

    public static final class Auto {
        public static final double ROBOT_MASS_KG = 53.932133;
        public static final double ROBOT_MOI_KG_M2 = 6.43;
        public static final double WHEEL_COF = 1.2;
        public static final double DRIVE_CURRENT_LIMIT_AMPS = 54.0;

        public static final double TRANSLATION_KP = 1.6;
        public static final double ROTATION_KP = 4.0;

        public static final double MAX_VELOCITY_MPS = 3.87;
        public static final double MAX_ACCEL_MPS_SQ = 7.0;
        public static final double MAX_ANGULAR_VELOCITY_RAD_PER_SEC = Math.toRadians(540.0);
        public static final double MAX_ANGULAR_ACCEL_RAD_PER_SEC_SQ = Math.toRadians(1718.87);
        public static final double AT_POSE_TOLERANCE_METERS = 0.05;

        public static final RobotConfig ROBOT_CONFIG = new RobotConfig(
            ROBOT_MASS_KG,
            ROBOT_MOI_KG_M2,
            new com.pathplanner.lib.config.ModuleConfig(
                WHEEL_RADIUS_METERS,
                MAX_LINEAR_SPEED_MPS,
                WHEEL_COF,
                DCMotor.getKrakenX60Foc(1),
                Drive.GEAR_REDUCTION,
                DRIVE_CURRENT_LIMIT_AMPS,
                1),
            MODULE_TRANSLATIONS);

        public static final PathConstraints PATH_CONSTRAINTS = new PathConstraints(
            MAX_VELOCITY_MPS,
            MAX_ACCEL_MPS_SQ,
            MAX_ANGULAR_VELOCITY_RAD_PER_SEC,
            MAX_ANGULAR_ACCEL_RAD_PER_SEC_SQ,
            12.0);
    }

    public static final class Gyro {
        public static final int PIGEON_ID = 24;
        public static final CANPort CAN_PORT = CANPort.CAN_S0;
    }

    public record ModuleConfig(
        String name,
        CANPort canPort,
        int driveMotorId,
        int steerMotorId,
        int encoderId,
        boolean steerInverted,
        boolean encoderInverted) {}

    public static final ModuleConfig[] MODULE_CONFIGS = {
        new ModuleConfig("FL", CANPort.CAN_S0, 0, 1, 8, true, false),
        new ModuleConfig("FR", CANPort.CAN_S0, 2, 3, 9, true, false),
        new ModuleConfig("BL", CANPort.CAN_S1, 4, 5, 10, true, false),
        new ModuleConfig("BR", CANPort.CAN_S1, 6, 7, 11, true, false),
    };
}
