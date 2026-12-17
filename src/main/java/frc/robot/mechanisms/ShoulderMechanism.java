package frc.robot.mechanisms;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;

import frc.robot.constants.Constants;

import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.controls.PositionVoltage;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;

/** can can can coder! */
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import org.wpilib.util.Alert;

import org.wpilib.command3.NeedsNameBuilderStage;

public class ShoulderMechanism implements Mechanism {
    private final TalonFX mShoulderPivot = new TalonFX(Constants.ShoulderPivotConstants.K_SHOULDER, new CANBus());
    private final CANcoder mShoulderEncoder = new CANcoder(Constants.ShoulderPivotConstants.CANCODER_ID, new CANBus());

    private final PositionVoltage mRequest = new PositionVoltage(0).withSlot(0);


    private double targetPositionRot = 0.0;
    private final double targetTolerance = Constants.ShoulderPivotConstants.ANGLE_TOLERANCE_ROT;

    private final Alert cancoderConfigRefreshAlert = new Alert("shoulder-cancoder-refresh",
        "failed to refresh shoulder CANcoder config", Alert.Level.HIGH);

    public ShoulderMechanism() {

        TalonFXConfiguration ShoulderConfiguration = new TalonFXConfiguration();

        ShoulderConfiguration.MotorOutput.Inverted = Constants.ShoulderPivotConstants.INVERTED_VALUE;
        /** the pivot needs brake -> when stopped, will stay in place rather than fall down */
        ShoulderConfiguration.MotorOutput.NeutralMode = NeutralModeValue.Brake;

        /** tuned PID constants */

        ShoulderConfiguration.Slot0.kP = Constants.ShoulderPivotConstants.KP;
        ShoulderConfiguration.Slot0.kI = Constants.ShoulderPivotConstants.KI;
        ShoulderConfiguration.Slot0.kD = Constants.ShoulderPivotConstants.KD;

        ShoulderConfiguration.Slot0.kS = Constants.ShoulderPivotConstants.KS;
        ShoulderConfiguration.Slot0.kG = Constants.ShoulderPivotConstants.KG;
        ShoulderConfiguration.Slot0.GravityType = GravityTypeValue.Arm_Cosine;

        /** voltage limitin' */
        ShoulderConfiguration.Voltage.PeakForwardVoltage = Constants.ShoulderPivotConstants.VOLTAGE_LIMIT;
        ShoulderConfiguration.Voltage.PeakReverseVoltage = -Constants.ShoulderPivotConstants.VOLTAGE_LIMIT;

        /** current limitin */
        ShoulderConfiguration.CurrentLimits.StatorCurrentLimit = Constants.ShoulderPivotConstants.CURRENT_LIMIT;
        ShoulderConfiguration.CurrentLimits.StatorCurrentLimitEnable = true;

        ShoulderConfiguration.CurrentLimits.SupplyCurrentLimit = Constants.ShoulderPivotConstants.SUPPLY_CURRENT_LIMIT;
        ShoulderConfiguration.CurrentLimits.SupplyCurrentLimitEnable = true;

        ShoulderConfiguration.SoftwareLimitSwitch.ForwardSoftLimitThreshold = Constants.ShoulderPivotConstants.MAX_ANGLE;
        ShoulderConfiguration.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;

        ShoulderConfiguration.SoftwareLimitSwitch.ReverseSoftLimitThreshold = Constants.ShoulderPivotConstants.MIN_ANGLE;
        ShoulderConfiguration.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        /** cancoder configurin' */

        CANcoderConfiguration encoderConfig = new CANcoderConfiguration();
        var refreshStatus = mShoulderEncoder.getConfigurator().refresh(encoderConfig);
        cancoderConfigRefreshAlert.set(!refreshStatus.isOK());

        /** change configuration if the refresh is successful */
        if (refreshStatus.isOK()) {
            double midRot = (Constants.ShoulderPivotConstants.MAX_ANGLE + Constants.ShoulderPivotConstants.MIN_ANGLE) / 2.0;
            double discontinuityRot = ((midRot + 0.5) % 1.0 + 1.0) % 1.0;

            encoderConfig.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;
            encoderConfig.MagnetSensor.AbsoluteSensorDiscontinuityPoint = discontinuityRot;

            /** offset of shoulder and encoder is 0 because the encoder is mounted directly on */
            mShoulderEncoder.getConfigurator().apply(encoderConfig);
        }
        /** connect cancoder to the shoulder talonfx */
        ShoulderConfiguration.Feedback.FeedbackRemoteSensorID = mShoulderEncoder.getDeviceID();
        ShoulderConfiguration.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RemoteCANcoder;

        /** since the sensor is mounted directly on pivot, one rotation of shoulder = one encoder rotation */
        ShoulderConfiguration.Feedback.SensorToMechanismRatio = 1.0;
        ShoulderConfiguration.Feedback.RotorToSensorRatio = Constants.ShoulderPivotConstants.GEAR_RATIO;

        /** apply configuration settings */
        mShoulderPivot.getConfigurator().apply(ShoulderConfiguration);

    }

    /**
     * set the target angle, make sure its within limits so it's within bounds of max/min angle
     * if outside of bounds, it'll just set at max or min depending on how off target is
     */

    public void setShoulderTargetAngleRot(double targetAngle) {
        targetPositionRot = Math.max(Constants.ShoulderPivotConstants.MIN_ANGLE,
            Math.min(targetAngle, Constants.ShoulderPivotConstants.MAX_ANGLE));
        mShoulderPivot.setControl(mRequest.withPosition(targetPositionRot));
    }

    public double getShoulderAngleRot() {
        return mShoulderPivot.getPosition().getValueAsDouble();
    }

    public TalonFX returnShoulder() {
        return mShoulderPivot;
    }

    public boolean atTargetAngle() {
        double currentPosition = mShoulderPivot.getPosition().getValueAsDouble();
        return Math.abs(currentPosition - targetPositionRot) < targetTolerance;
    }

    /** replaces the holdshoulderangle to command without name, can make more specific */
    private NeedsNameBuilderStage holdShoulderAngle(double targetAngle) {
        return run(coroutine -> {
            setShoulderTargetAngleRot(targetAngle);
            coroutine.park();
        });
    }

    /** if the shoulder is safe for arm full range of motion at input pos */
    public static boolean isSafeShoulderPos(double shoulderPosRot) {
        return shoulderPosRot >= Constants.PresetConstants.SHOULDER_SAFE_MIN_ANGLE;
    }

    public boolean isShoulderAtSafePos() {
        return isSafeShoulderPos(getShoulderAngleRot());
    }

    /** COMMAND FACTORIES! all intake, outtake, and carry commands */
    public Command intakeBall() {
        return holdShoulderAngle(Constants.PresetConstants.SHOULDER_INTAKE_ANGLE).named("Superstructure.Shoulder.IntakeBall");
    }

    public Command intakeGroundBall() {
        return holdShoulderAngle(Constants.PresetConstants.SHOULDER_GROUND_INTAKE_ANGLE).named("Superstructure.Shoulder.IntakeGroundBall");
    }

    public Command outtakeHighShelf() {
        return holdShoulderAngle(Constants.PresetConstants.SHOULDER_HIGH_OUTTAKE_ANGLE).named("Superstructure.Shoulder.OuttakeHigh");
    }

    public Command outtakeLowShelf() {
        return holdShoulderAngle(Constants.PresetConstants.SHOULDER_LOW_OUTTAKE_ANGLE).named("Superstructure.Shoulder.OuttakeLow");
    }

    public Command carryBall() {
        return holdShoulderAngle(Constants.PresetConstants.SHOULDER_CARRY_ANGLE).named("Superstructure.Shoulder.Carry");
    }

    public Command holdSafeAngle() {
        return holdShoulderAngle(Constants.PresetConstants.SHOULDER_SAFE_MIN_ANGLE).named("Superstructure.Shoulder.SafeAngle");
    }

}
