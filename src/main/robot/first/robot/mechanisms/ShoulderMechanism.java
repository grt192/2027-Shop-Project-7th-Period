package first.robot.mechanisms;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.controls.PositionVoltage;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

/** OH MY DAYS DO NOT FORGET THAT EVERYTHING IS IN RADIANS!! */

public class ShoulderSubsystem implements Mechanism{
    private final TalonFX mShoulderPivot = new TalonFX(Constants.ShoulderPivotConstants.K_SHOULDER);
    
    private double targetAngle = 0;
    private final PositionVoltage mrequest = new PositionVoltage(0).withSlot(0);

    public ShoulderSubsystem() {
        
        TalonFXConfiguration ShoulderConfiguration = new TalonFXConfiguration();
        ShoulderConfiguration.Feedback.SensorToMechanismRatio = Constants.ShoulderPivotConstants.GEAR_RATIO;
        /** the pivot needs brake -> when stopped, will stay in place rather than fall down */
        ShoulderConfiguration.MotorOutput.NeutralMode = NeutralModeValue.Brake;

        /** tuned PID constants */
    
        ShoulderConfiguration.Slot0.kP = Constants.ShoulderPivotConstants.KP;
        ShoulderConfiguration.Slot0.kI = Constants.ShoulderPivotConstants.KI;
        ShoulderConfiguration.Slot0.kD = Constants.ShoulderPivotConstants.KD;

        ShoulderConfiguration.Slot0.kS = Constants.ShoulderPivotConstants.KS;
        ShoulderConfiguration.Slot0.kG = Constants.ShoulderPivotConstants.KG;
        ShoulderConfiguration.Slot0.GravityType = GravityTypeValue.Arm_Cosine;


        /** apply configuration settings */
        mShoulderPivot.getConfigurator().apply(ShoulderConfiguration);

        double initialPositionRot = mShoulderPivot.getPosition().getValueAsDouble();
        mShoulderPivot.setControl(mrequest.withPosition(initialPositionRad));
}


 /** set the target angle, make sure its within limits so it's within bounds of max/min angle
  * if outside of bounds, it'll just set at max or min depending on how off target is*/

public void setShoulderTargetAngleRot(double targetDegrees) {
    /** get target degrees, clamp within voltage limits */
    double targetDegClamped = Math.max(Constants.ShoulderPivotConstants.MIN_ANGLE,
    Math.min(Constants.ShoulderPivotConstants.MAX_ANGLE, targetDegrees));
    /** convert degrees to motor rotations */
    double targetRot = targetDegClamped / 360.0;
    mShoulderPivot.setControl(mrequest.withPosition(targetRot));
  }

public double getShoulderAngleRot() {
        return mShoulderPivot.getPosition().getValueAsDouble();
}

public TalonFX returnShoulder()
    {return mShoulderPivot;}

public boolean atTargetAngle(double targetDegrees) {
        double currentRot = getShoulderAngleRot();
        double targetRot = targetDegrees / 360.0;
        double toleranceRot = Constants.ShoulderPivotConstants.ANGLE_TOLERANCE / 360.0;
        return Math.abs(currentRot - targetRot) < toleranceRot;
}

public Command setShoulderAngle(double targetDegrees) {
        return runOnce(() -> setShoulderTargetAngleRot(targetDegrees));
    }

/** COMMAND FACTORIES! all intake, outtake, and carry commands*/
public Command intakeBall() {
    return setShoulderAngle(Constants.PresetConstants.SHOULDER_INTAKE_ANGLE);
}

public Command outtakeHighShelf() {
    return setShoulderAngle(Constants.PresetConstants.SHOULDER_HIGH_OUTTAKE_ANGLE);
}

public Command outtakeLowShelf() {
    return setShoulderAngle(Constants.PresetConstants.SHOULDER_LOW_OUTTAKE_ANGLE);
}

public Command carryBall() {
    return setShoulderAngle(Constants.PresetConstants.SHOULDER_CARRY_ANGLE);
}

@Override
public void periodic() {
}
}