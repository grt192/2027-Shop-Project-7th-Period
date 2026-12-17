package frc.robot.mechanisms;

import org.wpilib.command3.Mechanism;
import org.wpilib.command3.NeedsNameBuilderStage;
import org.wpilib.hardware.bus.CANPort;
import com.ctre.phoenix6.CANBus;
import org.wpilib.command3.Command;

public class Superstructure implements Mechanism {

    public final CANBus canBus = new CANBus(CANPort.CAN_S1);
    private final ShoulderMechanism shoulder = new ShoulderMechanism(canBus);
    private final ArmMechanism arm = new ArmMechanism(canBus);
    private final EndEffectorMechanism endEffector = new EndEffectorMechanism(canBus);

    /**
     * move to the intake position and spin the end effector in, until interrupted
     */
    public Command intake() {
        return run(coroutine -> {
            coroutine.awaitAll(shoulder.intakeBall(), arm.intakeBall(), endEffector.intakeBall());
        }).named("Superstructure.Intake");
    }

    /**
     * move to the carry position, until interrupted. interrupting intake/outtake
     * already stops the end effector
     */
    public Command carry() {
        return run(coroutine -> {
            coroutine.awaitAll(shoulder.carryBall(), arm.carryBall());
        }).named("Superstructure.Carry");
    }

    /**
     * move to the low shelf, wait until both pivots get there, then spin the end
     * effector out
     */
    public Command outtakeLower() {
        return run(coroutine -> {
            coroutine.fork(shoulder.outtakeLowShelf(), arm.outtakeLowShelf());
            coroutine.waitUntil(() -> shoulder.atTargetAngle()
                && arm.atTargetAngle());
            coroutine.await(endEffector.outtakeBall());
        }).named("Superstructure.OuttakeLower");
    }

    /**
     * move to the high shelf, wait until both pivots get there, then spin the end
     * effector out
     */
    public Command outtakeUpper() {
        return run(coroutine -> {
            coroutine.fork(shoulder.outtakeHighShelf(), arm.outtakeHighShelf());
            coroutine.waitUntil(() -> shoulder.atTargetAngle()
                && arm.atTargetAngle());
            coroutine.await(endEffector.outtakeBall());
        }).named("Superstructure.OuttakeUpper");
    }

    /**
     * move to the carry position and spin the end effector in to keep the ball in,
     * until interrupted
     */
    public Command activeCarry() {
        return run(coroutine -> {
            coroutine.awaitAll(shoulder.carryBall(), arm.carryBall(), endEffector.intakeBall());
        }).named("Superstructure.ActiveCarry");
    }

    public Command moveToIntake() {
        return run(coroutine -> {
            coroutine.awaitAll(shoulder.intakeBall(), arm.intakeBall());
        }).named("Superstructure.MoveToIntake");
    }

    /**
     * public Command intakeGround() {
     * return run(coroutine -> {
     * coroutine.fork(shoulder.intakeGroundBall(), arm.intakeGroundBall());
     * coroutine.waitUntil(() -> shoulder.atTargetAngle()
     * && arm.atTargetAngle());
     * coroutine.await(endEffector.intakeBall());
     * }).named("Superstructure.IntakeGround");
     * }
     */

    private NeedsNameBuilderStage safeMove(Command shoulderCommand, Command armCommand) {
        return run(coroutine -> {
            if (shoulder.isShoulderSafe()) {
                coroutine.awaitAll(shoulderCommand, armCommand);
            } else {
                coroutine.await(armCommand);
                coroutine.await(shoulderCommand);
            }
        });
    }

    public Command safeCarry() {
        return safeMove(shoulder.carryBall(), arm.carryBall())
            .named("Superstructure.SafeCarry");
    }
}
