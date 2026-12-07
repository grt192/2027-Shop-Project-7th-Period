package frc.robot.commands;

import static org.wpilib.units.Units.Seconds;

import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.FlippingUtil;
import frc.robot.mechanisms.drive.Drive;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.function.Supplier;
import org.json.simple.JSONArray;
import org.json.simple.JSONObject;
import org.json.simple.parser.JSONParser;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.system.Filesystem;

public final class PathPlannerAutos {
    private static final Map<String, Supplier<Command>> NAMED_COMMANDS = new HashMap<>();

    private PathPlannerAutos() {}

    public static void registerNamedCommand(String name, Supplier<Command> command) {
        NAMED_COMMANDS.put(name, command);
    }

    public static Command load(Drive drive, String autoName) {
        try {
            Path file = Filesystem.getDeployDirectory().toPath().resolve("pathplanner/autos/" + autoName + ".auto");
            JSONObject json = (JSONObject) new JSONParser().parse(Files.readString(file));

            String version = String.valueOf(json.get("version"));
            if (!version.startsWith("2025")) {
                throw new IOException("unsupported .auto version " + version);
            }

            boolean choreo = Boolean.TRUE.equals(json.get("choreoAuto"));
            JSONObject root = (JSONObject) json.get("command");
            List<PathPlannerPath> paths = new ArrayList<>();
            Command body = build(drive, root, choreo, paths);

            if (!Boolean.TRUE.equals(json.get("resetOdom")) || paths.isEmpty()) {
                return Command.sequence(body).named(autoName);
            }

            PathPlannerPath firstPath = paths.get(0);
            Optional<Pose2d> startPose = firstPath.getStartingHolonomicPose();
            if (startPose.isEmpty()) {
                return Command.sequence(body).named(autoName);
            }

            Command resetPose = Command.noRequirements(coroutine -> {
                Pose2d pose = startPose.get();
                if (drive.shouldFlipPath() && !firstPath.preventFlipping) {
                    pose = FlippingUtil.flipFieldPose(pose);
                }
                drive.setPose(pose);
            }).named(autoName + ".ResetPose");
            return Command.sequence(resetPose, body).named(autoName);
        } catch (Exception e) {
            DriverStationErrors.reportError("Failed to load auto " + autoName + ": " + e.getMessage(), false);
            Logger.recordOutput("Auto/LoadError", autoName + ": " + e.getMessage());
            return none(autoName + ".FailedToLoad");
        }
    }

    private static Command build(Drive drive, JSONObject json, boolean choreo, List<PathPlannerPath> paths) throws Exception {
        String type = (String) json.get("type");
        JSONObject data = (JSONObject) json.get("data");

        return switch (type) {
            case "wait" -> waitCommand(data);
            case "named" -> namedCommand((String) data.get("name"));
            case "path" -> pathCommand(drive, (String) data.get("pathName"), choreo, paths);
            case "sequential" -> {
                Command[] children = children(drive, data, choreo, paths);
                yield children.length == 0 ? none("Sequence") : Command.sequence(children).named("Sequence");
            }
            case "parallel" -> {
                Command[] children = children(drive, data, choreo, paths);
                yield children.length == 0 ? none("Parallel") : Command.parallel(children).named("Parallel");
            }
            case "race" -> {
                Command[] children = children(drive, data, choreo, paths);
                yield children.length == 0 ? none("Race") : Command.race(children).named("Race");
            }
            case "deadline" -> {
                Command[] children = children(drive, data, choreo, paths);
                if (children.length == 0) {
                    yield none("Deadline");
                }
                Command[] rest = new Command[children.length - 1];
                System.arraycopy(children, 1, rest, 0, rest.length);
                yield rest.length == 0
                    ? Command.parallel(children[0]).named("Deadline")
                    : Command.parallel(children[0]).optional(rest).named("Deadline");
            }
            default -> none("Unknown." + type);
        };
    }

    private static Command[] children(Drive drive, JSONObject data, boolean choreo, List<PathPlannerPath> paths) throws Exception {
        JSONArray array = (JSONArray) data.get("commands");
        Command[] commands = new Command[array.size()];
        for (int i = 0; i < array.size(); i++) {
            commands[i] = build(drive, (JSONObject) array.get(i), choreo, paths);
        }
        return commands;
    }

    private static Command waitCommand(JSONObject data) {
        Object waitTime = data.get("waitTime");
        double seconds = waitTime instanceof Number number
            ? number.doubleValue()
            : ((Number) ((JSONObject) waitTime).get("val")).doubleValue();
        return Command.waitFor(Seconds.of(seconds)).named("Wait " + seconds);
    }

    private static Command namedCommand(String name) {
        Supplier<Command> command = NAMED_COMMANDS.get(name);
        if (command == null) {
            DriverStationErrors.reportWarning("Named command " + name + " is not registered", false);
            return none(name + ".NotRegistered");
        }
        return command.get();
    }

    private static Command pathCommand(Drive drive, String pathName, boolean choreo, List<PathPlannerPath> paths) throws Exception {
        if (pathName == null) {
            return none("Path.Empty");
        }
        PathPlannerPath path = choreo
            ? PathPlannerPath.fromChoreoTrajectory(pathName)
            : PathPlannerPath.fromPathFile(pathName);
        paths.add(path);
        return drive.followPath(path, "Path." + pathName);
    }

    private static Command none(String name) {
        return Command.noRequirements(coroutine -> {}).named(name);
    }
}
