package frc.robot.mechanisms;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;

import frc.robot.constants.Constants;
import frc.robot.constants.Constants.ArmPivotConstants;
import frc.utils.LoggedTunableNumber;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.controls.PositionVoltage;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.NeedsNameBuilderStage;
import org.wpilib.math.controller.ArmFeedforward;
import org.wpilib.util.Alert;

public class ArmMechanism implements Mechanism {
    private final TalonFX mArmPivot = new TalonFX(Constants.ArmPivotConstants.K_ARM, new CANBus());
    private final CANcoder mArmEncoder = new CANcoder(Constants.ArmPivotConstants.CANCODER_ID, new CANBus());

    private final PositionVoltage mrequest = new PositionVoltage(0).withSlot(0);

    private final LoggedTunableNumber kP = new LoggedTunableNumber("Arm/kP", ArmPivotConstants.KP);
    private final LoggedTunableNumber kI = new LoggedTunableNumber("Arm/kI", ArmPivotConstants.KI);
    private final LoggedTunableNumber kD = new LoggedTunableNumber("Arm/kD", ArmPivotConstants.KD);
    private final LoggedTunableNumber kS = new LoggedTunableNumber("Arm/kS", ArmPivotConstants.KS);
    private final LoggedTunableNumber kG = new LoggedTunableNumber("Arm/kG", ArmPivotConstants.KG);

    private final LoggedTunableNumber.Watcher pidWatcher = LoggedTunableNumber.watch(kP, kI, kD);
    private final LoggedTunableNumber.Watcher ffWatcher = LoggedTunableNumber.watch(kS, kG);

    private final Slot0Configs pidConfigs = new Slot0Configs()
        .withKP(kP.get())
        .withKI(kI.get())
        .withKD(kD.get());
    private final ArmFeedforward feedforwardModel = new ArmFeedforward(kS.get(), kG.get(), 0.0);

    private double targetPositionRot = 0.0;
    private final double targetTolerance = Constants.ArmPivotConstants.ANGLE_TOLERANCE_ROT;

    private final Alert cancoderConfigRefreshAlert = new Alert("arm-cancoder-refresh",
        "failed to refresh arm CANcoder config", Alert.Level.HIGH);


    public ArmMechanism() {

        TalonFXConfiguration ArmConfiguration = new TalonFXConfiguration();
        ArmConfiguration.Feedback.SensorToMechanismRatio = Constants.ArmPivotConstants.GEAR_RATIO;
        /** the pivot needs brake -> when stopped, will stay in place rather than fall down */
        ArmConfiguration.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        ArmConfiguration.MotorOutput.Inverted = Constants.ArmPivotConstants.INVERTED_VALUE;

        /** tuned PID constants */

        ArmConfiguration.Slot0 = pidConfigs;

        /**
         * voltage limitin'
         * voltage = how much goes into motor, current = how much is drawn from battery
         * voltage limit is to prevent drawing too much current and burning out motor
         */
        ArmConfiguration.Voltage.PeakForwardVoltage = Constants.ArmPivotConstants.VOLTAGE_LIMIT;
        ArmConfiguration.Voltage.PeakReverseVoltage = -Constants.ArmPivotConstants.VOLTAGE_LIMIT;

        /** current limitin */
        ArmConfiguration.CurrentLimits.StatorCurrentLimit = Constants.ArmPivotConstants.CURRENT_LIMIT;
        ArmConfiguration.CurrentLimits.StatorCurrentLimitEnable = true;

        ArmConfiguration.CurrentLimits.SupplyCurrentLimit = Constants.ArmPivotConstants.SUPPLY_CURRENT_LIMIT;
        ArmConfiguration.CurrentLimits.SupplyCurrentLimitEnable = true;

        ArmConfiguration.SoftwareLimitSwitch.ForwardSoftLimitThreshold = Constants.ArmPivotConstants.MAX_ANGLE;
        ArmConfiguration.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;

        ArmConfiguration.SoftwareLimitSwitch.ReverseSoftLimitThreshold = Constants.ArmPivotConstants.MIN_ANGLE;
        ArmConfiguration.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;

        /** cancoder configurin' */

        CANcoderConfiguration encoderConfig = new CANcoderConfiguration();
        var refreshStatus = mArmEncoder.getConfigurator().refresh(encoderConfig);
        cancoderConfigRefreshAlert.set(!refreshStatus.isOK());

        if (refreshStatus.isOK()) {
            double midRot = (Constants.ArmPivotConstants.MAX_ANGLE + Constants.ArmPivotConstants.MIN_ANGLE) / 2.0;
            double discontinuityRot = ((midRot + 0.5) % 1.0 + 1.0) % 1.0;

            encoderConfig.MagnetSensor.SensorDirection = SensorDirectionValue.Clockwise_Positive;
            encoderConfig.MagnetSensor.AbsoluteSensorDiscontinuityPoint = discontinuityRot;

            mArmEncoder.getConfigurator().apply(encoderConfig);
        }
        ArmConfiguration.Feedback.FeedbackRemoteSensorID = mArmEncoder.getDeviceID();
        ArmConfiguration.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RemoteCANcoder;

        ArmConfiguration.Feedback.SensorToMechanismRatio = 1.0;
        ArmConfiguration.Feedback.RotorToSensorRatio = Constants.ArmPivotConstants.GEAR_RATIO;
        /** apply configuration settings */
        mArmPivot.getConfigurator().apply(ArmConfiguration);
    }


    /**
     * set the target angle, make sure its within limits so it's within bounds of max/min angle
     * if outside of bounds, it'll just set at max or min depending on how off target is
     */

    public void setArmTargetAngleRot(double targetAngle) {
        /** clamp voltage like before, but contiuously update same variable targetpositionrot */
        targetPositionRot = Math.max(Constants.ArmPivotConstants.MIN_ANGLE,
            Math.min(targetAngle, Constants.ArmPivotConstants.MAX_ANGLE));
        mArmPivot.setControl(mrequest.withPosition(targetPositionRot));
    }

    public double getArmAngleRot() {
        return mArmPivot.getPosition().getValueAsDouble();
    }

    public TalonFX returnArm() {
        return mArmPivot;
    }

    public boolean atTargetAngle() {
        /** comapre the current angle with the target angle, continuously updated (prev reading of target) */
        double currentPosition = mArmPivot.getPosition().getValueAsDouble();
        return Math.abs(currentPosition - targetPositionRot) < targetTolerance;
    }

    private NeedsNameBuilderStage holdArmAngle(double targetAngle) {
        return run(coroutine -> {
            setArmTargetAngleRot(targetAngle);
            coroutine.park();
        });
    }

    /** if the arm is safe for shoulder full range of motion at input pos */
    public static boolean isSafeArmPos(double armPosRot) {
        return armPosRot >= Constants.PresetConstants.ARM_SAFE_MIN_ANGLE;
    }

    public boolean isArmAtSafePos() {
        return isSafeArmPos(getArmAngleRot());
    }

    /** COMMAND FACTORIES! all intake, outtake, and carry commands */
    public Command intakeBall() {
        return holdArmAngle(Constants.PresetConstants.ARM_INTAKE_ANGLE).named("Superstructure.Arm.IntakeBall");
    }

    public Command intakeGroundBall() {
        return holdArmAngle(Constants.PresetConstants.ARM_GROUND_INTAKE_ANGLE).named("Superstructure.Arm.IntakeGroundBall");
    }

    public Command outtakeHighShelf() {
        return holdArmAngle(Constants.PresetConstants.ARM_HIGH_OUTTAKE_ANGLE).named("Superstructure.Arm.OuttakeHigh");
    }

    public Command outtakeLowShelf() {
        return holdArmAngle(Constants.PresetConstants.ARM_LOW_OUTTAKE_ANGLE).named("Superstructure.Arm.OuttakeLow");
    }

    public Command carryBall() {
        return holdArmAngle(Constants.PresetConstants.ARM_CARRY_ANGLE).named("Superstructure.Arm.Carry");
    }

    public Command holdSafeAngle() {
        return holdArmAngle(Constants.PresetConstants.ARM_SAFE_MIN_ANGLE).named("Superstructure.Arm.SafeAngle");
    }

    public void periodic() {
        pidWatcher.ifChanged(
            mArmPivot.getConfigurator().apply(
                pidConfigs.withKP(kP.get())
                    .withKI(kI.get())));
    }
}
