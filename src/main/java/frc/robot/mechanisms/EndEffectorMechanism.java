package frc.robot.mechanisms;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import frc.robot.constants.Constants;

import com.ctre.phoenix6.controls.VoltageOut;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;

public class EndEffectorMechanism implements Mechanism {

    private final TalonFX mEndEffector = new TalonFX(Constants.EndEffectorConstants.K_END_EFFECTOR, new CANBus());
    private final VoltageOut mVoltage = new VoltageOut(0);
    public static final InvertedValue INVERTED_VALUE = InvertedValue.CounterClockwise_Positive;

    public EndEffectorMechanism() {
        /** configure motors */
        TalonFXConfiguration EndEffectorConfiguration = new TalonFXConfiguration();
        EndEffectorConfiguration.MotorOutput.Inverted = INVERTED_VALUE;

        /** apply configuation, set the brake (EF stops) as neutral (0V behavior) */
        EndEffectorConfiguration.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        mEndEffector.getConfigurator().apply(EndEffectorConfiguration);

    }

    /** function for stopping the motor, if needed */
    public void stopEndEffector() {
        mEndEffector.stopMotor();
    }

    public double getEndEffectorSpeed() {
        return mEndEffector.getVelocity().getValueAsDouble();
    }

    public TalonFX returnEndEffector() {
        return mEndEffector;
    }

    public void setEndEffectorVoltage(double targetVolts) {
        double clampedVolts = Math.max(-Constants.EndEffectorConstants.MAX_VOLTAGE, Math.min(Constants.EndEffectorConstants.MAX_VOLTAGE, targetVolts));
        mEndEffector.setControl(mVoltage.withOutput(clampedVolts));
    }

    /** sets negative velocity for outtake, so that motor reverse direction and spins outwards */
    /** CHECK IF NEED TO SWITCH */

    public void setIntakeVelocity() {
        setEndEffectorVoltage(Math.abs(Constants.PresetConstants.END_EFFECTOR_INTAKE_VOLTAGE));
    }

    public void setOuttakeVelocity() {
        setEndEffectorVoltage(-Math.abs(Constants.PresetConstants.END_EFFECTOR_OUTTAKE_VOLTAGE));
    }

    /** intake, outtake commands */
    public Command intakeBall() {
        return runRepeatedly(this::setIntakeVelocity).whenExited(this::stopEndEffector).named("Superstructure.EndEffector.IntakeBall");
    }

    public Command outtakeBall() {
        return runRepeatedly(this::setOuttakeVelocity).whenExited(this::stopEndEffector).named("Superstructure.EndEffector.OuttakeBall");
    }

    public Command carryBall() {
        return runRepeatedly(this::stopEndEffector).named("Superstructure.EndEffector.CarryBall");
    }
}

