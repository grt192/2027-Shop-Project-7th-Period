package frc.robot.mechanisms;

import org.wpilib.command3.Mechanism;

import org.wpilib.command3.Command;

public class Superstructure implements Mechanism {
    private final ShoulderMechanism shoulder = new ShoulderMechanism();
    private final ArmMechanism arm = new ArmMechanism();
    private final EndEffectorMechanism endEffector = new EndEffectorMechanism();

   /** move to the intake position and spin the end effector in, until interrupted */
    public Command intake() {
        return run(coroutine -> {
            coroutine.awaitAll(shoulder.intakeBall(), arm.intakeBall(), endEffector.intakeBall());
        }).named("Superstructure.Intake");
    }

    /** move to the carry position, until interrupted. interrupting intake/outtake already stops the end effector */
    public Command carry() {
        return run(coroutine -> {
            coroutine.awaitAll(shoulder.carryBall(), arm.carryBall());
        }).named("Superstructure.Carry");
    }

    /** move to the low shelf, wait until both pivots get there, then spin the end effector out */
    public Command outtakeLower() {
        return run(coroutine -> {
            coroutine.fork(shoulder.outtakeLowShelf(), arm.outtakeLowShelf());
            coroutine.waitUntil(() ->
                shoulder.atTargetAngle()
                && arm.atTargetAngle());
            coroutine.await(endEffector.outtakeBall());
        }).named("Superstructure.OuttakeLower");
    }

    /** move to the high shelf, wait until both pivots get there, then spin the end effector out */
    public Command outtakeUpper() {
        return run(coroutine -> {
            coroutine.fork(shoulder.outtakeHighShelf(), arm.outtakeHighShelf());
            coroutine.waitUntil(() ->
                shoulder.atTargetAngle()
                && arm.atTargetAngle());
            coroutine.await(endEffector.outtakeBall());
        }).named("Superstructure.OuttakeUpper");
    }

    /** move to the carry position and spin the end effector in to keep the ball in, until interrupted */
    public Command activeCarry() {
        return run(coroutine -> {
            coroutine.awaitAll(shoulder.carryBall(), arm.carryBall(), endEffector.intakeBall());
        }).named("Superstructure.ActiveCarry");
    }

    public Command alternatingSwing() {
        return run(coroutine -> {
            /** start out w using the high shelf for outtake, change this boolean to alternate */
            boolean useHighShelf = true;

            while (true) {
                /** once the shoulder is at the intake position within tolerance */
                coroutine.fork(shoulder.intakeBall()); coroutine.waitUntil(shoulder::atTargetAngle);
              
                /** flips the boolean for next run so it alternates sehlves each time */
                boolean highRun = useHighShelf; useHighShelf = !useHighShelf;
                
                /** calls commands based on boolean state */
                Command outtakeMove = highRun ? shoulder.outtakeHighShelf() : shoulder.outtakeLowShelf();

                coroutine.fork(outtakeMove);
                coroutine.waitUntil(shoulder::atTargetAngle);
            }
        }).named("Alternating Swing Auto");
    }

    public Command moveToIntake() {
        return run(coroutine -> {
            coroutine.awaitAll(shoulder.intakeBall(), arm.intakeBall());
        }).named("Superstructure.MoveToIntake");
    }

    public Command intakeGround() {
        return run(coroutine -> {
            coroutine.fork(shoulder.intakeGroundBall(), arm.intakeGroundBall());
            coroutine.waitUntil(() ->
                shoulder.atTargetAngle()
                && arm.atTargetAngle());
            coroutine.await(endEffector.intakeBall());
        }).named("Superstructure.IntakeGround");
    }

}


