package frc.robot;

import frc.robot.constants.AutonConstants;
import frc.robot.constants.Constants.FieldConstants;

import java.util.List;
import java.util.function.Supplier;

import org.wpilib.command3.Command;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.Units;
import org.wpilib.system.Timer;

import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.IdealStartingState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.Waypoint;
import com.pathplanner.lib.pathfinding.Pathfinding;
import com.pathplanner.lib.util.FlippingUtil;

public class Drive {
  /** set the default path constraints */
    private static final PathConstraints defaultConstraints = new PathConstraints(
        AutonConstants.MAX_LINEAR_VELOCITY_MPS, 
        AutonConstants.MAX_LINEAR_ACCELERATION_MPS, 
        AutonConstants.MAX_ANGULAR_VELOCITY_RPS * 2.0 * Math.PI,
        AutonConstants.MAX_ANGULAR_ACCELERATION_RPS * 2.0 * Math.PI
    );

      private static final RobotConfig robotConfig = new RobotConfig(
        AutonConstants.ROBOT_MASS_KG,
        AutonConstants.ROBOT_MOI,
        new ModuleConfig(
          frc.robot.constants.DriveConstants.WHEEL_RADIUS_METERS,
          frc.robot.constants.DriveConstants.MAX_LINEAR_SPEED_MPS,
          AutonConstants.WHEEL_COF,
          DCMotor.getKrakenX60Foc(1),
          frc.robot.constants.DriveConstants.Drive.SUPPLY_CURRENT_LIMIT_AMPS,
          1),
        frc.robot.constants.DriveConstants.MODULE_TRANSLATIONS);

    private Drive() {}
      /** PID controller used to track PathPlanner-generated trajectories. */
    private static final PPHolonomicDriveController controller =
      new PPHolonomicDriveController(
        new PIDConstants(AutonConstants.TRANSLATION_KP, 0.0, 0.0),
        new PIDConstants(AutonConstants.ROTATION_KP, 0.0, 0.0));

  /** all flipping/alliance stuff happens here 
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

  
  public static Command driveToPose(frc.robot.mechanisms.drive.Drive swerve,
      Supplier<Pose2d> blueAllianceTarget,String name) {
      
      return swerve.run(coroutine -> {
        /** get current and ending positions for path */
            Pose2d start = swerve.getPose();
            Pose2d target = flipForAlliance(blueAllianceTarget.get());

            /**  already within tolerance then skip driving*/
            if (start.getTranslation().getDistance(target.getTranslation()) < AutonConstants.POSE_TOLERANCE_IN * 0.0254) {
              swerve.stop(); return;
            }

            /** calculate the vector that needs to be traveled to get to target from current/initial point */
            double dx = target.getX() - start.getX();
            double dy = target.getY() - start.getY();
            Rotation2d travelAngle = new Rotation2d(dx, dy);

            /** the two waypoints (end, current) in the pathplanner fror path*/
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
      
            /** generated trajectory from current pose */
             var generatedTrajectory =
                straightPath.generateTrajectory(
                    swerve.getChassisVelocities(), swerve.getRotation(), robotConfig);

             /** get total and current times, can check progress */
            double startTime = Timer.getTimestamp();
            double totalDuration = generatedTrajectory.getTotalTimeSeconds();

            /** while its still going, keep track of time elapsed and find the goal state */
            while (Timer.getTimestamp() - startTime < totalDuration) {
              double elapsed = Timer.getTimestamp() - startTime;
              var targetState = generatedTrajectory.sample(elapsed);
              /** check, constantly recalcualate swerve as needed
               * yield so that other commands can run, but this will keep running until the path is completed
               */
              ChassisVelocities speeds =
                  controller.calculateRobotRelativeSpeeds(swerve.getPose(), targetState);
              swerve.runVelocity(speeds);
              coroutine.yield();
            }

            swerve.stop();
          })
      .whenCanceled(swerve::stop)
      .named(name);
}}