// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.constants;

public final class Constants {
    public static class OperatorConstants {
        public static final int K_DRIVER_CONTROLLER_PORT = 0;
    }
    public static class ShoulderPivotConstants {

        public static final int K_SHOULDER = 3;
        public static final int CANCODER_ID = 4;
        public static final double ANGLE_TOLERANCE_ROT = 1;

        public static final double KP = 1;
        public static final double KI = 1;
        public static final double KD = 1;
        public static final double KS = 1;
        public static final double KG = 1;

        public static final double MAX_ANGLE = 1;
        public static final double MIN_ANGLE = 1;

        public static final double GEAR_RATIO = 1;

        public static final double VOLTAGE_LIMIT = 1;
        public static final double CURRENT_LIMIT = 1;
        public static final double SUPPLY_CURRENT_LIMIT = 1;
    }
    public static class ArmPivotConstants {

        public static final int K_ARM = 2;
        public static final int CANCODER_ID = 4;

        public static final double ANGLE_TOLERANCE_ROT = 1;

        public static final double KP = 1;
        public static final double KI = 1;
        public static final double KD = 1;
        public static final double KS = 1;
        public static final double KG = 1;

        public static final double MAX_ANGLE = 1;
        public static final double MIN_ANGLE = 1;

        public static final double GEAR_RATIO = 1;

        public static final double VOLTAGE_LIMIT = 1;
        public static final double CURRENT_LIMIT = 1;
        public static final double SUPPLY_CURRENT_LIMIT = 1;

    }

    public static class EndEffectorConstants {

        public static final int K_END_EFFECTOR = 3;
        public static final double RPS_TOLERANCE = 1;

        public static final double MAX_VOLTAGE = 1;

    }

    public static class PresetConstants {
        public static final double END_EFFECTOR_OUTTAKE_VOLTAGE = 1;
        public static final double END_EFFECTOR_INTAKE_VOLTAGE = 1;

        /** carrying ball */
        public static final double SHOULDER_CARRY_ANGLE = 1;
        public static final double ARM_CARRY_ANGLE = 1;

        /** intaking ball */
        public static final double SHOULDER_INTAKE_ANGLE = 1;
        public static final double ARM_INTAKE_ANGLE = 1;

        /** outtaking low shelf */
        public static final double SHOULDER_LOW_OUTTAKE_ANGLE = 1;
        public static final double ARM_LOW_OUTTAKE_ANGLE = 1;

        /** outtaking high shelf */
        public static final double SHOULDER_HIGH_OUTTAKE_ANGLE = 1;
        public static final double ARM_HIGH_OUTTAKE_ANGLE = 1;

        /** ground intake */
        public static final double SHOULDER_GROUND_INTAKE_ANGLE = 1;
        public static final double ARM_GROUND_INTAKE_ANGLE = 1;

    }

    public static class FieldConstants {
        public static final double FIELD_WIDTH_IN = 1;
        public static final double FIELD_LENGTH_IN = 1;
    }

}
