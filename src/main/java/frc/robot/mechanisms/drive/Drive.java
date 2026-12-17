package frc.robot.mechanisms.drive;

import frc.robot.constants.AutonConstants;
import frc.robot.constants.Constants.FieldConstants;
import frc.robot.constants.DriveConstants;
import frc.robot.mechanisms.vision.TimestampedVisionUpdate;
import frc.utils.ComponentStatus.BrakeMode;

import java.util.function.Consumer;
import java.util.List;
import java.util.Optional;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.util.Units;
import org.wpilib.system.Timer;

import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.IdealStartingState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.Waypoint;
import com.pathplanner.lib.util.FlippingUtil;
import com.pathplanner.lib.config.PIDConstants;

public class Drive implements Mechanism {
    private final GyroIO gyroIO;
    private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();
    private final Module[] modules = new Module[4];

    private final SwerveDriveKinematics kinematics = new SwerveDriveKinematics(DriveConstants.MODULE_TRANSLATIONS);
    private final SwerveDrivePoseEstimator poseEstimator;

    private SwerveModulePosition[] lastModulePositions = new SwerveModulePosition[4];
    private Rotation2d rawGyroRotation = Rotation2d.ZERO;
    private Consumer<Pose2d> poseResetListener = pose -> {
    };
    private Rotation2d driverHeadingOffset = Rotation2d.ZERO;
    private Optional<Alliance> appliedAlliance = Optional.empty();

    public Drive(GyroIO gyroIO, ModuleIO flIO, ModuleIO frIO, ModuleIO blIO, ModuleIO brIO) {
        this.gyroIO = gyroIO;
        modules[0] = new Module(flIO, DriveConstants.MODULE_CONFIGS[0].name());
        modules[1] = new Module(frIO, DriveConstants.MODULE_CONFIGS[1].name());
        modules[2] = new Module(blIO, DriveConstants.MODULE_CONFIGS[2].name());
        modules[3] = new Module(brIO, DriveConstants.MODULE_CONFIGS[3].name());

        for (int i = 0; i < 4; i++) {
            lastModulePositions[i] = new SwerveModulePosition();
        }
        poseEstimator = new SwerveDrivePoseEstimator(kinematics, rawGyroRotation, lastModulePositions, Pose2d.ZERO);

        Scheduler.getDefault().addPeriodic(this::periodic);

        if (!robotConfig.hasValidConfig()) {
            DriverStationErrors.reportError("PathPlanner config doesn't match the code, check the alerts: ", false);
        }
    }

    private void periodic() {
        gyroIO.updateInputs(gyroInputs);
        Logger.processInputs("Drive/Gyro", gyroInputs);
        for (Module module : modules) {
            module.updateInputs();
            module.periodic();
        }

        SwerveModulePosition[] modulePositions = getModulePositions();
        if (gyroInputs.connected) {
            rawGyroRotation = Rotation2d.fromRotations(gyroInputs.yawPositionRot);
        } else {
            Twist2d twist = kinematics.toTwist2d(lastModulePositions, modulePositions);
            rawGyroRotation = rawGyroRotation.plus(Rotation2d.fromRadians(twist.dtheta));
        }
        lastModulePositions = modulePositions;
        poseEstimator.update(rawGyroRotation, modulePositions);
        updateAlliance();

        Logger.recordOutput("Drive/Pose", getPose());
        Logger.recordOutput("Drive/Heading/RawGyro", rawGyroRotation);
        Logger.recordOutput("Drive/Heading/UsingWheelHeading", !gyroInputs.connected);
        Logger.recordOutput("Drive/Heading/Field", getRotation());
        Logger.recordOutput("Drive/Heading/DriverOffset", driverHeadingOffset);
        Logger.recordOutput("Drive/Heading/Driver", getDriverHeading());
        Logger.recordOutput("Drive/MeasuredStates", getModuleVelocities());
        Logger.recordOutput("Drive/MeasuredChassisVelocities", getChassisVelocities());
    }

    public void runVelocity(ChassisVelocities velocities) {
        ChassisVelocities discretized = velocities.discretize(DriveConstants.LOOP_PERIOD_SECS);
        SwerveModuleVelocity[] setpoints = SwerveDriveKinematics.desaturateWheelVelocities(
            kinematics.toSwerveModuleVelocities(discretized),
            DriveConstants.MAX_LINEAR_SPEED_MPS);

        SwerveModuleVelocity[] optimized = new SwerveModuleVelocity[4];
        for (int i = 0; i < 4; i++) {
            optimized[i] = modules[i].runSetpoint(setpoints[i]);
        }

        Logger.recordOutput("Drive/SetpointStates", setpoints);
        Logger.recordOutput("Drive/OptimizedSetpointStates", optimized);
    }

    public void stop() {
        runVelocity(new ChassisVelocities());
    }

    public void stopWithX() {
        SwerveModuleVelocity[] setpoints = new SwerveModuleVelocity[4];
        SwerveModuleVelocity[] optimized = new SwerveModuleVelocity[4];
        for (int i = 0; i < 4; i++) {
            setpoints[i] = new SwerveModuleVelocity(0.0, DriveConstants.MODULE_TRANSLATIONS[i].getAngle().orElse(Rotation2d.ZERO));
            optimized[i] = modules[i].runSetpoint(setpoints[i]);
        }
        Logger.recordOutput("Drive/SetpointStates", setpoints);
        Logger.recordOutput("Drive/OptimizedSetpointStates", optimized);
    }

    public void setBrakeMode(BrakeMode mode) {
        for (Module module : modules) {
            module.setBrakeMode(mode);
        }
    }

    public Command joystickDrive(DoubleSupplier xSupplier, DoubleSupplier ySupplier, DoubleSupplier omegaSupplier) {
        return run(coroutine -> {
            double lastInputTime = Timer.getTimestamp();
            while (true) {
                double x = MathUtil.applyDeadband(xSupplier.getAsDouble(), DriveConstants.JOYSTICK_DEADBAND);
                double y = MathUtil.applyDeadband(ySupplier.getAsDouble(), DriveConstants.JOYSTICK_DEADBAND);
                double omega = MathUtil.applyDeadband(omegaSupplier.getAsDouble(), DriveConstants.JOYSTICK_DEADBAND);

                if (x != 0.0 || y != 0.0 || omega != 0.0) {
                    lastInputTime = Timer.getTimestamp();
                } else if (Timer.getTimestamp() - lastInputTime > DriveConstants.X_LOCK_DELAY_SECS) {
                    stopWithX();
                    coroutine.yield();
                    continue;
                }

                double magnitude = Math.min(Math.hypot(x, y), 1.0);
                double direction = Math.atan2(y, x);
                magnitude = magnitude * magnitude;
                omega = Math.copySign(omega * omega, omega);

                ChassisVelocities fieldRelative = new ChassisVelocities(
                    magnitude * Math.cos(direction) * DriveConstants.MAX_LINEAR_SPEED_MPS,
                    magnitude * Math.sin(direction) * DriveConstants.MAX_LINEAR_SPEED_MPS,
                    omega * DriveConstants.MAX_ANGULAR_SPEED_RAD_PER_SEC);
                runVelocity(fieldRelative.toRobotRelative(getDriverHeading()));
                coroutine.yield();
            }
        })
            .whenCanceled(this::stop)
            .named("Drive.JoystickDrive");
    }

    public Command stopCommand() {
        return runRepeatedly(this::stop).named("Drive.Stop");
    }

    public Command xLockCommand() {
        return runRepeatedly(this::stopWithX).named("Drive.XLock");
    }

    public Command resetDriverHeadingCommand() {
        return run(coroutine -> resetDriverHeading()).named("Drive.ResetDriverHeading");
    }

    public SwerveModulePosition[] getModulePositions() {
        SwerveModulePosition[] positions = new SwerveModulePosition[4];
        for (int i = 0; i < 4; i++) {
            positions[i] = modules[i].getPosition();
        }
        return positions;
    }

    public SwerveModuleVelocity[] getModuleVelocities() {
        SwerveModuleVelocity[] velocities = new SwerveModuleVelocity[4];
        for (int i = 0; i < 4; i++) {
            velocities[i] = modules[i].getVelocity();
        }
        return velocities;
    }

    public ChassisVelocities getChassisVelocities() {
        return kinematics.toChassisVelocities(getModuleVelocities());
    }

    public Pose2d getPose() {
        return poseEstimator.getEstimatedPosition();
    }

    public Rotation2d getRotation() {
        return getPose().getRotation();
    }

    private void updateAlliance() {
        Optional<Alliance> alliance = MatchState.getAlliance();
        if (alliance.isEmpty() || alliance.equals(appliedAlliance) || !RobotState.isDisabled()) {
            return;
        }
        appliedAlliance = alliance;

        Rotation2d allianceForward = getAllianceForward(alliance.get());
        setPose(new Pose2d(getPose().getTranslation(), allianceForward));
        driverHeadingOffset = allianceForward;
        Logger.recordOutput("Drive/Heading/AppliedAlliance", alliance.get().toString());
    }

    public static Rotation2d getAllianceForward(Alliance alliance) {
        return alliance == Alliance.RED ? Rotation2d.PI : Rotation2d.ZERO;
    }

    public Rotation2d getDriverHeading() {
        return getRotation().minus(driverHeadingOffset);
    }

    public void resetDriverHeading() {
        driverHeadingOffset = getRotation();
        Logger.recordOutput("Drive/Heading/DriverResetAt", getRotation());
    }

    public void setPose(Pose2d pose) {
        poseEstimator.resetPosition(rawGyroRotation, getModulePositions(), pose);
        poseResetListener.accept(pose);
        Logger.recordOutput("Drive/Heading/PoseResetTo", pose);
    }

    public void setPoseResetListener(Consumer<Pose2d> listener) {
        poseResetListener = listener;
    }

    public void addVisionMeasurement(TimestampedVisionUpdate update) {
        poseEstimator.addVisionMeasurement(update.pose().toPose2d(), update.timestamp(), update.stdDevs());
    }

    public SwerveDriveKinematics getKinematics() {
        return kinematics;
    }

    /** set the default path constraints */
    private static final PathConstraints defaultConstraints = new PathConstraints(
        AutonConstants.MAX_LINEAR_VELOCITY_MPS,
        AutonConstants.MAX_LINEAR_ACCELERATION_MPS,
        AutonConstants.MAX_ANGULAR_VELOCITY_RPS * 2.0 * Math.PI,
        AutonConstants.MAX_ANGULAR_ACCELERATION_RPS * 2.0 * Math.PI);

    private static final RobotConfig robotConfig = new RobotConfig(
        AutonConstants.ROBOT_MASS_KG,
        AutonConstants.ROBOT_MOI,
        new ModuleConfig(
            frc.robot.constants.DriveConstants.WHEEL_RADIUS_METERS,
            frc.robot.constants.DriveConstants.MAX_LINEAR_SPEED_MPS,
            AutonConstants.WHEEL_COF,
            DCMotor.getKrakenX60Foc(1),
            frc.robot.constants.AutonConstants.GEARBOX_RATIO,
            frc.robot.constants.DriveConstants.Drive.SUPPLY_CURRENT_LIMIT_AMPS,
            1),
        frc.robot.constants.DriveConstants.MODULE_TRANSLATIONS);


    /** PID controller used to track PathPlanner-generated trajectories. */
    private static final PPHolonomicDriveController controller =
        new PPHolonomicDriveController(
            new PIDConstants(AutonConstants.TRANSLATION_KP, 0.0, 0.0),
            new PIDConstants(AutonConstants.ROTATION_KP, 0.0, 0.0));

    /**
     * all flipping/alliance stuff happens here
     */

    static {
        FlippingUtil.fieldSizeX = Units.inchesToMeters(FieldConstants.FIELD_LENGTH_IN);
        FlippingUtil.fieldSizeY = Units.inchesToMeters(FieldConstants.FIELD_WIDTH_IN);
    }

    public static boolean isRedAlliance() {
        return MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED;
    }

    /** default blue, if red then automatically flip the pose w relation to field */
    public static Pose2d flipForAlliance(Pose2d bluePose) {
        return isRedAlliance() ? FlippingUtil.flipFieldPose(bluePose) : bluePose;
    }

    /**
     * 2a.) get basic followPath command
     * 2b.) get path file from PathPlanner and make an overload that follows a path by name
     * 2c.) alliance flipping
     * 2d.) drive to pose (go from current location to another part of field)
     */

    public Command followPath(Supplier<PathPlannerPath> pathSupplier, String name) {
        return run(
            coroutine -> {
                PathPlannerPath path = pathSupplier.get();
                /** in case there's no path available, just stop */
                if (path == null) {
                    stop();
                    return;
                }

                /** generate the trajectory */
                var generatedTrajectory = path.generateTrajectory(getChassisVelocities(), getRotation(), robotConfig);
                controller.reset(getPose(), getChassisVelocities());

                /** get starting and total duration epxected */
                double startTime = Timer.getTimestamp();
                double totalDuration = generatedTrajectory.getTotalTimeSeconds();

                /** while its still going, keep track of time elapsed and find the goal state */
                while (Timer.getTimestamp() - startTime < totalDuration) {
                    double elapsed = Timer.getTimestamp() - startTime;
                    var targetState = generatedTrajectory.sample(elapsed);
                    /**
                     * check, constantly recalcualate swerve as needed
                     * yield so that other commands can run, but this will keep running until the path is completed
                     */
                    ChassisVelocities speeds =
                        controller.calculateRobotRelativeSpeeds(getPose(), targetState);
                    runVelocity(speeds);
                    coroutine.yield();
                }

                stop();
            })
                .whenCanceled(this::stop)
                .named(name);
    }

    /** overload, takes in path name and makes the robot follow path */
    public Command followPath(String pathName) {
        var path = loadPath(pathName);
        return followPath(() -> path, "Path." + pathName);
    }

    /**
     * loading path from generated ones
     * flip flip if red alliance
     */
    public static PathPlannerPath loadPath(String pathName) {
        try {
            PathPlannerPath path = PathPlannerPath.fromPathFile(pathName);
            if (isRedAlliance()) {
                path = path.flipPath();
            }
            path.preventFlipping = true;
            return path;
        } catch (Exception e) {
            DriverStationErrors.reportError(
                "Failed to load path " + pathName + ": " + e.getMessage(), false);
            return null;
        }
    }


    public void resetToPathStart(String pathName) {
        PathPlannerPath path = loadPath(pathName);

        if (path == null) {
            return;
        }

        path.getStartingHolonomicPose().ifPresent(this::setPose);
    }

    public Command driveToPose(Supplier<Pose2d> blueAllianceTarget, String name) {

        return run(coroutine -> {
            /** get current and endin positions for path */
            Pose2d start = getPose();
            Pose2d target = flipForAlliance(blueAllianceTarget.get());

            /** already within tolerance then skip driving */
            if (start.getTranslation().getDistance(target.getTranslation()) < AutonConstants.POSE_TOLERANCE_IN * 0.0254) {
                stop();
                return;
            }

            /** calculate the vector that needs to be traveled to get to target from current/initial point */
            double dx = target.getX() - start.getX();
            double dy = target.getY() - start.getY();
            Rotation2d travelAngle = new Rotation2d(dx, dy);

            /** the two waypoints (end, current) in the pathplanner fror path */
            List<Waypoint> waypoints =
                PathPlannerPath.waypointsFromPoses(
                    new Pose2d(start.getTranslation(), travelAngle),
                    new Pose2d(target.getTranslation(), travelAngle));

            /** ayy we creating a path from these points */
            PathPlannerPath straightPath =
                new PathPlannerPath(
                    waypoints,
                    defaultConstraints,
                    /** create */
                    new IdealStartingState(0.0, start.getRotation()),
                    new GoalEndState(0.0, target.getRotation()));
            straightPath.preventFlipping = true;
            coroutine.await(followPath(() -> straightPath, name + ".FollowPath"));
        })
            .whenCanceled(this::stop)
            .named(name);
    }
}
