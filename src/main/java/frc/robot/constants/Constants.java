// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.constants;

import com.ctre.phoenix6.signals.InvertedValue;

public final class Constants {
    public static class OperatorConstants {
        public static final int K_DRIVER_CONTROLLER_PORT = 0;
    }

    public static class ShoulderPivotConstants {

        public static final int K_SHOULDER = 14;
        public static final int CANCODER_ID = 15;
        public static final double ANGLE_TOLERANCE_ROT = 0.001;

        public static final double KP = 100;
        public static final double KI = 0;
        public static final double KD = 0.4;
        public static final double KS = 0.089;
        public static final double KG = .15;

        public static final double MAX_ANGLE = 0.166;
        public static final double MIN_ANGLE = -0.091;

        public static final double GEAR_RATIO = 1;

        public static final double VOLTAGE_LIMIT = 13;
        public static final double CURRENT_LIMIT = 70;
        public static final double SUPPLY_CURRENT_LIMIT = 80;
        public static final InvertedValue INVERTED_VALUE = InvertedValue.CounterClockwise_Positive;

    }

    public static class ArmPivotConstants {

        public static final int K_ARM = 16;
        public static final int CANCODER_ID = 17;

        public static final double ANGLE_TOLERANCE_ROT = 0.001;

        public static final double KP = 40;
        public static final double KI = 0;
        public static final double KD = 0.1;
        public static final double KS = 0.4;
        public static final double KG = 0;

        public static final double MAX_ANGLE = 0.279;
        public static final double MIN_ANGLE = -0.341;

        public static final double GEAR_RATIO = 1;

        public static final double VOLTAGE_LIMIT = 13;
        public static final double CURRENT_LIMIT = 70;
        public static final double SUPPLY_CURRENT_LIMIT = 80;
        public static final InvertedValue INVERTED_VALUE = InvertedValue.Clockwise_Positive;


    }

    public static class EndEffectorConstants {

        public static final int K_END_EFFECTOR = 18;
        public static final double RPS_TOLERANCE = 1;

        public static final double MAX_VOLTAGE = 13;
        public static final InvertedValue INVERTED_VALUE = InvertedValue.CounterClockwise_Positive;


    }

    public static class PresetConstants {
        public static final double END_EFFECTOR_OUTTAKE_VOLTAGE = -12;
        public static final double END_EFFECTOR_INTAKE_VOLTAGE = 12;

        /** carrying ball */
        public static final double SHOULDER_CARRY_ANGLE = -0.091;
        public static final double ARM_CARRY_ANGLE = 0.281;

        /** intaking ball */
        public static final double SHOULDER_INTAKE_ANGLE = 0.317;
        public static final double ARM_INTAKE_ANGLE = 0.060;

        /** outtaking low shelf */
        public static final double SHOULDER_LOW_OUTTAKE_ANGLE = -0.018;
        public static final double ARM_LOW_OUTTAKE_ANGLE = -0.168;

        /** outtaking high shelf */
        public static final double SHOULDER_HIGH_OUTTAKE_ANGLE = 0.167;
        public static final double ARM_HIGH_OUTTAKE_ANGLE = -0.106;

        /** ground intake */
        public static final double SHOULDER_GROUND_INTAKE_ANGLE = 1;
        public static final double ARM_GROUND_INTAKE_ANGLE = 1;

        /** safe range of arm motion */
        public static final double SHOULDER_SAFE_MIN_ANGLE = 1;
        public static final double ARM_SAFE_MIN_ANGLE = 1;

    }

    public static class FieldConstants {
        public static final double FIELD_WIDTH_IN = 1;
        public static final double FIELD_LENGTH_IN = 1;
    }

}
