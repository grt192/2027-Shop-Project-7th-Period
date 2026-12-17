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

    /**
     * move to the carry position, then spin the rollers in or hold them stopped depending on
     * activateRollers, until interrupted
     *
     * the shoulder only goes down to its safe angle until the arm is safe, so the end
     * effector can't hit the bumper coming from the high shelf
     */
    private NeedsNameBuilderStage carryWithRollers(BooleanSupplier activateRollers) {
        return run(coroutine -> {
            coroutine.fork(arm.carryBall(), shoulder.holdSafeAngle());
            coroutine.waitUntil(arm::isArmAtSafePos);
            coroutine.fork(shoulder.carryBall());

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
     *
     * the arm only goes down to its safe angle until the shoulder is safe, so the end
     * effector can't hit the bumper coming from carry
     */
    public Command outtakeUpper() {
        return run(coroutine -> {
            coroutine.fork(shoulder.outtakeHighShelf(), arm.holdSafeAngle());
            coroutine.waitUntil(shoulder::isShoulderAtSafePos);
            coroutine.fork(arm.outtakeHighShelf());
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
}
