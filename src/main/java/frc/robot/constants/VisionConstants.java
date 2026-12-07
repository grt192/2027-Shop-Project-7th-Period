package frc.robot.constants;

import frc.robot.mechanisms.vision.CameraConfig;
import java.io.IOException;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.util.Units;
import org.wpilib.system.Filesystem;

public final class VisionConstants {
    private VisionConstants() {}

    public static final Field FIELD_LAYOUT = loadFieldLayout("sp27-field-layout.json");
    public static final double FIELD_X_M = FIELD_LAYOUT.getFieldLength();
    public static final double FIELD_Y_M = FIELD_LAYOUT.getFieldWidth();

    public static final double ROBOT_RADIUS_M = 0.4191;
    public static final double XY_TOLERANCE_M = 0.5;
    public static final double Z_TOLERANCE_M = 0.25;

    public static final double MIN_X_M = ROBOT_RADIUS_M - XY_TOLERANCE_M;
    public static final double MAX_X_M = FIELD_X_M - (ROBOT_RADIUS_M - XY_TOLERANCE_M);
    public static final double MIN_Y_M = ROBOT_RADIUS_M - XY_TOLERANCE_M;
    public static final double MAX_Y_M = FIELD_Y_M - (ROBOT_RADIUS_M - XY_TOLERANCE_M);

    public static final double STD_DIST_PWR = 1.2;
    public static final double XY_COEFF_MULTI_TAG = 0.01;
    public static final double XY_COEFF_SINGLE_TAG = 0.01;
    public static final double THETA_COEFF = 0.03;

    public static final double TARGET_LOG_TIME_SECS = 0.1;

    public static final CameraConfig CAMERA_CONFIG_1 = new CameraConfig(
        "1",
        new Transform3d(
            Units.inchesToMeters(27.5 / 2 - 16.75),
            Units.inchesToMeters(27.5 / 2 - 2.75),
            Units.inchesToMeters(11.5),
            new Rotation3d(Math.PI, -Math.toRadians(30), -Math.PI / 2.0)),
        1.0);

    public static final CameraConfig CAMERA_CONFIG_2 = new CameraConfig(
        "2",
        new Transform3d(
            Units.inchesToMeters(-(27.5 / 2 - 1.5)),
            Units.inchesToMeters(-(27.5 / 2 - 6.5)),
            Units.inchesToMeters(18.75),
            new Rotation3d(0.0, -Math.toRadians(21), -Math.PI / 2.0)),
        1.0);

    public static final CameraConfig CAMERA_CONFIG_3 = new CameraConfig(
        "3",
        new Transform3d(
            Units.inchesToMeters(-(27.5 / 2 - 2.5)),
            Units.inchesToMeters(-(27.5 / 2 - 10.5)),
            Units.inchesToMeters(15),
            new Rotation3d(0.0, -Math.toRadians(11), Math.PI)),
        1.0);

    private static Field loadFieldLayout(String fileName) {
        try {
            return Field.loadFromFile(Filesystem.getDeployDirectory().toPath().resolve(fileName));
        } catch (IOException e) {
            throw new RuntimeException("Failed to load field layout " + fileName, e);
        }
    }
}
