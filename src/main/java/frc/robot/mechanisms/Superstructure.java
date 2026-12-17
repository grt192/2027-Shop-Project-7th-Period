package frc.robot.mechanisms;

import org.wpilib.command3.Mechanism;
import org.wpilib.command3.NeedsNameBuilderStage;
import java.util.function.BooleanSupplier;
import org.wpilib.command3.Command;

public class Superstructure implements Mechanism {
    private final ShoulderMechanism shoulder = new ShoulderMechanism();
    private final ArmMechanism arm = new ArmMechanism();
    private final EndEffectorMechanism endEffector = new EndEffectorMechanism();

    /**
     * move to the intake position and spin the end effector in, until interrupted
     */
    public Command intake() {
        return run(coroutine -> {
            coroutine.awaitAll(shoulder.intakeBall(), arm.intakeBall(), endEffector.intakeBall());
        }).named("Superstructure.Intake");
    }

    private NeedsNameBuilderStage carryWithRollers(BooleanSupplier activateRollers) {
        return run(coroutine -> {
            coroutine.fork(shoulder.carryBall(), arm.carryBall());

            while (true) {
                boolean rollersOn = activateRollers.getAsBoolean();
                Command rollerCommand = rollersOn ? endEffector.intakeBall() : endEffector.carryBall();

                coroutine.await(
                    rollerCommand.until(() -> activateRollers.getAsBoolean() != rollersOn)
                        .named(rollersOn ? "Superstructure.Carry.RollersOn" : "Superstructure.Carry.RollersOff"));
            }
        });
    }

    public Command carry(BooleanSupplier activateRollers) {
        return carryWithRollers(activateRollers).named("Superstructure.Carry");
    }

    public Command passiveCarry() {
        return carryWithRollers(() -> false).named("Superstructure.PassiveCarry");
    }

    public Command activeCarry() {
        return carryWithRollers(() -> true).named("Superstructure.ActiveCarry");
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
