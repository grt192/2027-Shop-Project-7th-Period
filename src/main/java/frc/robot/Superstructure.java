package frc.robot;

import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Command;

import frc.robot.mechanisms.ArmMechanism;
import frc.robot.mechanisms.ShoulderMechanism;
import frc.robot.mechanisms.EndEffectorMechanism;

public class Superstructure implements Mechanism {
    private final ShoulderMechanism shoulder = new ShoulderMechanism();
    private final ArmMechanism arm = new ArmMechanism();
    private final EndEffectorMechanism endEffector = new EndEffectorMechanism();

   /** move to the intake position and spin the end effector in, until interrupted */
    public Command intake() {
        return run(coroutine -> {
            coroutine.awaitAll(shoulder.intakeBall(), arm.intakeBall(), endEffector.intakeBall());
        }).named("Intake");
    }

    /** move to the carry position, until interrupted. interrupting intake/outtake already stops the end effector */
    public Command carry() {
        return run(coroutine -> {
            coroutine.awaitAll(shoulder.carryBall(), arm.carryBall());
        }).named("Carry");
    }

    /** move to the low shelf, wait until both pivots get there, then spin the end effector out */
    public Command outtakeLower() {
        return run(coroutine -> {
            coroutine.fork(shoulder.outtakeLowShelf(), arm.outtakeLowShelf());
            coroutine.waitUntil(() ->
                shoulder.atTargetAngle(Constants.PresetConstants.SHOULDER_LOW_OUTTAKE_ANGLE)
                && arm.atTargetAngle(Constants.PresetConstants.ARM_LOW_OUTTAKE_ANGLE));
            coroutine.await(endEffector.outtakeBall());
        }).named("Outtake Lower");
    }

    /** move to the high shelf, wait until both pivots get there, then spin the end effector out */
    public Command outtakeUpper() {
        return run(coroutine -> {
            coroutine.fork(shoulder.outtakeHighShelf(), arm.outtakeHighShelf());
            coroutine.waitUntil(() ->
                shoulder.atTargetAngle(Constants.PresetConstants.SHOULDER_HIGH_OUTTAKE_ANGLE)
                && arm.atTargetAngle(Constants.PresetConstants.ARM_HIGH_OUTTAKE_ANGLE));
            coroutine.await(endEffector.outtakeBall());
        }).named("Outtake Upper");
    }

}


