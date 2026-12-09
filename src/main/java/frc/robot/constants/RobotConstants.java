package frc.robot.constants;

import org.wpilib.framework.RobotBase;

public final class RobotConstants {
    public static final Mode CURRENT_MODE = RobotBase.isReal() ? Mode.REAL : Mode.SIM;
    public static final boolean TUNING_MODE = true;

    public enum Mode {
        REAL,
        SIM,
        REPLAY
    }
}
