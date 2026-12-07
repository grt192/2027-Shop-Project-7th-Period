package frc.robot.mechanisms;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.controls.PositionVoltage;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;

import frc.robot.Constants;

public class ArmMechanism implements Mechanism {
    private final TalonFX mArmPivot = new TalonFX(Constants.ArmPivotConstants.K_ARM,new CANBus());
    
    private final PositionVoltage mrequest = new PositionVoltage(0).withSlot(0);

    public ArmMechanism() {
        
        TalonFXConfiguration ArmConfiguration = new TalonFXConfiguration();
        ArmConfiguration.Feedback.SensorToMechanismRatio = Constants.ArmPivotConstants.GEAR_RATIO;
        /** the pivot needs brake -> when stopped, will stay in place rather than fall down */
        ArmConfiguration.MotorOutput.NeutralMode = NeutralModeValue.Brake;

        /** tuned PID constants */
    
        ArmConfiguration.Slot0.kP = Constants.ArmPivotConstants.KP;
        ArmConfiguration.Slot0.kI = Constants.ArmPivotConstants.KI;
        ArmConfiguration.Slot0.kD = Constants.ArmPivotConstants.KD;

        ArmConfiguration.Slot0.kS = Constants.ArmPivotConstants.KS;
        ArmConfiguration.Slot0.kG = Constants.ArmPivotConstants.KG;
        ArmConfiguration.Slot0.GravityType = GravityTypeValue.Arm_Cosine;


        /** apply configuration settings */
        mArmPivot.getConfigurator().apply(ArmConfiguration);

        double initialPositionRot = mArmPivot.getPosition().getValueAsDouble();
        mArmPivot.setControl(mrequest.withPosition(initialPositionRot));
}


 /** set the target angle, make sure its within limits so it's within bounds of max/min angle
  * if outside of bounds, it'll just set at max or min depending on how off target is*/

public void setArmTargetAngleRot(double targetDegrees) {
    /** get target degrees, clamp within voltage limits */
    double targetDegClamped = Math.max(Constants.ArmPivotConstants.MIN_ANGLE,
    Math.min(Constants.ArmPivotConstants.MAX_ANGLE, targetDegrees));
    /** convert degrees to motor rotations */
    double targetRot = targetDegClamped / 360.0;
    mArmPivot.setControl(mrequest.withPosition(targetRot));
  }

public double getArmAngleRot() {
        return mArmPivot.getPosition().getValueAsDouble();
}

public TalonFX returnArm()
    {return mArmPivot;}

public boolean atTargetAngle(double targetDegrees) {
        double currentRot = getArmAngleRot();
        double targetRot = targetDegrees / 360.0;
        double toleranceRot = Constants.ArmPivotConstants.ANGLE_TOLERANCE / 360.0;
        return Math.abs(currentRot - targetRot) < toleranceRot;
}

public Command setArmAngle(double targetDegrees) {
        return run(coroutine -> {
        setArmTargetAngleRot(targetDegrees); while (!atTargetAngle(targetDegrees)) {
            coroutine.park();} }).named("Set Arm Angle");}

/** COMMAND FACTORIES! all intake, outtake, and carry commands*/
public Command intakeBall() {
    return setArmAngle(Constants.PresetConstants.ARM_INTAKE_ANGLE);
}

public Command outtakeHighShelf() {
    return setArmAngle(Constants.PresetConstants.ARM_HIGH_OUTTAKE_ANGLE);
}

public Command outtakeLowShelf() {
    return setArmAngle(Constants.PresetConstants.ARM_LOW_OUTTAKE_ANGLE);
}

public Command carryBall() {
    return setArmAngle(Constants.PresetConstants.ARM_CARRY_ANGLE);
}

public void periodic() {
}
}