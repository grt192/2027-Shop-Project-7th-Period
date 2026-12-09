package frc.robot;

import frc.robot.constants.AutonConstants;
import frc.robot.constants.Constants.FieldConstants;

import static frc.robot.constants.AutonConstants.TRANSLATION_KP;

import java.util.function.Supplier;

import static frc.robot.constants.AutonConstants.ROTATION_KP;

import org.wpilib.command3.Command;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.util.Units;

import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.util.FlippingUtil;

public class Drive {
  /** set the default path constraints */
    private static final PathConstraints defaultConstraints = new PathConstraints(
        AutonConstants.MAX_LINEAR_VELOCITY_MPS, 
        AutonConstants.MAX_LINEAR_ACCELERATION_MPS, 
        Units.degreesToRadians(AutonConstants.MAX_ANGULAR_VELOCITY_RPS), 
        Units.degreesToRadians(AutonConstants.MAX_ANGULAR_ACCELERATION_RPS)  
    );
    
  /** functions needed: 
   * a - get basic followPath command
	b - get path file from PathPlanner and make an overload that follows a path by name
	c - Alliance flipping
	d - drive to pose (go from current location to another part of field) */  

    private Drive() {}
    /** PID based loop that keeps the robot on set path */
    private static final PPHolonomicDriveController controller =
      new PPHolonomicDriveController(
        new PIDConstants(AutonConstants.TRANSLATION_KP, 0.0, 0.0), new PIDConstants(AutonConstants.ROTATION_KP, 0.0, 0.0));

  /** all flipping/alliance stuff happens here 
  */

  static {
    FlippingUtil.fieldSizeX = FieldConstants.FIELD_LENGTH_IN;
    FlippingUtil.fieldSizeY = FieldConstants.FIELD_WIDTH_IN;
  }

    public static boolean isRedAlliance() {
        return MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED;
  }

  /** default blue, if red then automatically flip the pose w relation to field */
  public static Pose2d flipForAlliance(Pose2d bluePose) {
    return isRedAlliance() ? FlippingUtil.flipFieldPose(bluePose) : bluePose;
  }

  
  public Command driveToPose(Drive swerve, Supplier<PathPlannerPath> pathSupplier, String name) {
    return driveToPose(swerve, pathSupplier, name);
  }
}
