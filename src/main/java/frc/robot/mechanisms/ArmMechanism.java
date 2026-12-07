package frc.robot.mechanisms;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.controls.PositionVoltage;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.NeedsNameBuilderStage;

import frc.robot.Constants;

public class ArmMechanism implements Mechanism {
    private final TalonFX mArmPivot = new TalonFX(Constants.ArmPivotConstants.K_ARM,new CANBus());
    
    private final PositionVoltage mrequest = new PositionVoltage(0).withSlot(0);
    
    private double targetPositionRot = 0.0;
    private final double targetTolerance = Constants.ArmPivotConstants.ANGLE_TOLERANCE_ROT; 
    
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

private void setArmTargetAngleRot(double targetAngle) {
    /** clamp voltage like before, but contiuously update same variable targetpositionrot */
        targetPositionRot = Math.max(Constants.ArmPivotConstants.MIN_ANGLE,
        Math.min(targetAngle, Constants.ArmPivotConstants.MAX_ANGLE));
        mArmPivot.setControl(mrequest.withPosition(targetPositionRot));
}

public double getArmAngleRot() {
        return mArmPivot.getPosition().getValueAsDouble();
}

public TalonFX returnArm()
    {return mArmPivot; 
}

public boolean atTargetAngle() {
    /** comapre the current angle with the target angle, continuously updated (prev reading of target) */
        double currentPosition = mArmPivot.getPosition().getValueAsDouble();
        return Math.abs(currentPosition - targetPositionRot) < targetTolerance;
}

/** unnamed: each preset below names it */
private NeedsNameBuilderStage holdArmAngle(double targetAngle) {
        return run(coroutine -> {setArmTargetAngleRot(targetAngle);
        coroutine.park(); });
}

/** COMMAND FACTORIES! all intake, outtake, and carry commands*/
public Command intakeBall() {
    return holdArmAngle(Constants.PresetConstants.ARM_INTAKE_ANGLE).named("Superstructure.Arm.IntakeBall");
}

public Command outtakeHighShelf() {
    return holdArmAngle(Constants.PresetConstants.ARM_HIGH_OUTTAKE_ANGLE).named("Superstructure.Arm.OuttakeHighShelf");
}

public Command outtakeLowShelf() {
    return holdArmAngle(Constants.PresetConstants.ARM_LOW_OUTTAKE_ANGLE).named("Superstructure.Arm.OuttakeLowShelf");
}

public Command carryBall() {
    return holdArmAngle(Constants.PresetConstants.ARM_CARRY_ANGLE).named("Superstructure.Arm.CarryBall");
}

public void periodic() {
}
}