package frc.robot.general;

import java.io.File;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.function.BiConsumer;
import java.util.function.Function;
import java.util.function.ToDoubleFunction;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.fasterxml.jackson.core.StreamReadFeature;
import com.fasterxml.jackson.core.json.JsonReadFeature;
import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import com.fasterxml.jackson.databind.json.JsonMapper;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.commands.MoveBackCommand;
import frc.robot.commands.MoveForwardCommand;
import frc.robot.commands.MoveLeftCommand;
import frc.robot.commands.MoveRightCommand;
import frc.robot.subsystems.swerve.SwerveSubsystem;

/**
 * Sets up all driver controls from deploy/controls.jsonc.
 * <p>
 * controls.jsonc is the only place controls are defined. It says which
 * controller, button or axis triggers which action. This class only knows
 * how to turn an action name (like "brake") into a Command.
 * <p>
 * Each controller has a "buttons" section, plus one section per modifier
 * ("withBack", "withStart"). A binding in "withBack" fires only while Back is
 * held, and a binding in "buttons" fires only while no modifier is held, so
 * the same button can safely do different things in each section.
 * <p>
 * See docs/configuring-controls.md for how to edit the file. To add a new
 * kind of action, add it to the {@link Action} enum at the top of this class.
 */
public class ControlSetup {
    /** Name of the controls file inside the deploy directory. */
    public static final String kControlsFileName = "controls.jsonc";

    // =============================================== BEGIN EDITABLE SECTION ===========================================

    // ============================================================================
    // ACTIONS: every action a button can run in controls.jsonc.
    // To hook a button up to a new command:
    //   1. Add an entry below. Its first argument is the name used in controls.jsonc,
    //      and any more arguments are numbers the action needs from the binding.
    //   2. Add the name to the ACTIONS list in the comments at the top of controls.jsonc
    //      (the tests fail if you forget).
    //   3. Bind a button to it in controls.jsonc.
    // Inside create(): s = this ControlSetup (s.drivetrain, s.maxSpeed, ...),
    // c = the controller the button is on, p = the binding (read numbers with p.get("name")).
    // ============================================================================

    /** Every action a button can trigger. See the steps above for adding one. */
    private enum Action {
        MOVE_FORWARD("moveForward", "speedFraction", "seconds") {
            Command create(ControlSetup s, CommandXboxController c, JsonNode p) {
                return MoveForwardCommand.create(s.drivetrain, s.maxSpeed * 
                    p.get("speedFraction").asDouble(), p.get("seconds").asDouble());
            }
        },
        MOVE_BACK("moveBack", "speedFraction", "seconds") {
            Command create(ControlSetup s, CommandXboxController c, JsonNode p) {
                return MoveBackCommand.create(s.drivetrain, s.maxSpeed * 
                    p.get("speedFraction").asDouble(), p.get("seconds").asDouble());
            }
        },
        MOVE_LEFT("moveLeft", "speedFraction", "seconds") {
            Command create(ControlSetup s, CommandXboxController c, JsonNode p) {
                return MoveLeftCommand.create(s.drivetrain, s.maxSpeed * 
                    p.get("speedFraction").asDouble(), p.get("seconds").asDouble());
            }
        },
        MOVE_RIGHT("moveRight", "speedFraction", "seconds") {
            Command create(ControlSetup s, CommandXboxController c, JsonNode p) {
                return MoveRightCommand.create(s.drivetrain, s.maxSpeed * 
                    p.get("speedFraction").asDouble(), p.get("seconds").asDouble());
            }
        },
        BRAKE("brake") {
            Command create(ControlSetup s, CommandXboxController c, JsonNode p) {
                final var brake = new SwerveRequest.SwerveDriveBrake();
                return s.drivetrain.applyRequest(() -> brake);
            }
        },
        POINT_WHEELS_AT_LEFT_STICK("pointWheelsAtLeftStick") {
            Command create(ControlSetup s, CommandXboxController c, JsonNode p) {
                final var point = new SwerveRequest.PointWheelsAt();
                return s.drivetrain.applyRequest(() ->
                    point.withModuleDirection(new Rotation2d(-c.getLeftY(), -c.getLeftX()))
                );
            }
        },
        SEED_FIELD_CENTRIC("seedFieldCentric") {
            Command create(ControlSetup s, CommandXboxController c, JsonNode p) {
                return s.drivetrain.runOnce(s.drivetrain::seedFieldCentric);
            }
        },
        SYSID_DYNAMIC_FORWARD("sysIdDynamicForward") {
            Command create(ControlSetup s, CommandXboxController c, JsonNode p) {
                return s.drivetrain.sysIdDynamic(Direction.kForward);
            }
        },
        SYSID_DYNAMIC_REVERSE("sysIdDynamicReverse") {
            Command create(ControlSetup s, CommandXboxController c, JsonNode p) {
                return s.drivetrain.sysIdDynamic(Direction.kReverse);
            }
        },
        SYSID_QUASISTATIC_FORWARD("sysIdQuasistaticForward") {
            Command create(ControlSetup s, CommandXboxController c, JsonNode p) {
                return s.drivetrain.sysIdQuasistatic(Direction.kForward);
            }
        },
        SYSID_QUASISTATIC_REVERSE("sysIdQuasistaticReverse") {
            Command create(ControlSetup s, CommandXboxController c, JsonNode p) {
                return s.drivetrain.sysIdQuasistatic(Direction.kReverse);
            }
        };
        // Add new actions above this line. The rest of the enum doesn't need editing.

        final String jsonName;
        final List<String> requiredParams;

        Action(String jsonName, String... requiredParams) {
            this.jsonName = jsonName;
            this.requiredParams = Arrays.asList(requiredParams);
        }

        /** Builds the command for this action. Required params are already checked. */
        abstract Command create(ControlSetup setup, CommandXboxController controller, JsonNode params);

        static Action fromJsonName(String name) {
            for (Action action : values()) {
                if (action.jsonName.equals(name)) {
                    return action;
                }
            }
            return null;
        }
    }

    // ============================================================================
    // SUBSYSTEMS: what actions can use, through "s." in create() above.
    // When you add a subsystem, add a field and a constructor parameter for it here,
    // then pass it in where RobotContainer creates the ControlSetup.
    // ============================================================================

    private final SwerveSubsystem drivetrain;
    private final double maxSpeed;
    private final double maxAngularRate;

    /**
     * @param drivetrain     The swerve drivetrain the controls drive.
     * @param maxSpeed       Top linear speed in meters per second; "speedFraction" params are a fraction of this.
     * @param maxAngularRate Top rotation speed in radians per second.
     */
    public ControlSetup(SwerveSubsystem drivetrain, double maxSpeed, double maxAngularRate) {
        this.drivetrain = drivetrain;
        this.maxSpeed = maxSpeed;
        this.maxAngularRate = maxAngularRate;
    }

    // =============================================== END OF EDITABLE SECTION ===========================================

    // ============================================================================
    // Everything below reads controls.jsonc, checks it, and creates the bindings.
    // You shouldn't need to edit it to add or change controls.
    // ============================================================================

    /** Reads controls.jsonc from the deploy directory and binds every control in it. */
    public void configure() {
        configure(new File(Filesystem.getDeployDirectory(), kControlsFileName));
    }

    /**
     * Reads the given controls file and binds every control in it.
     * <p>
     * If the file is missing, isn't valid JSON, or repeats a key, this throws,
     * since the robot would have no reliable controls. It also throws if two
     * bindings use the same physical input (see {@link BindingRegistry}). A
     * single bad binding is reported to the Driver Station and skipped, so one
     * typo doesn't take out every control.
     */
    public void configure(File file) {
        List<String> errors = new ArrayList<>();
        ControlConfig config = parse(file, errors);
        for (String error : errors) {
            DriverStation.reportError(file.getName() + ": " + error, false);
        }

        Map<String, CommandXboxController> controllers = new HashMap<>();
        config.controllers().forEach((name, port) -> controllers.put(name, new CommandXboxController(port)));

        // Every input is claimed right before it's bound, so nothing can be bound twice.
        BindingRegistry registry = new BindingRegistry();
        try {
            if (config.drive() != null) {
                claimDrive(config, config.drive(), registry);
                bindDrive(config.drive(), controllers.get(config.drive().controller()));
            }
            for (BindingSpec binding : config.bindings()) {
                claimBinding(config, binding, registry);
                bindAction(binding, controllers.get(binding.controller()));
            }
        } catch (IllegalStateException e) {
            DriverStation.reportError(file.getName() + ": " + e.getMessage(), false);
            throw e;
        }
    }

    /** Button names usable in controls.jsonc, mapped to the matching controller trigger. */
    private static final Map<String, Function<CommandXboxController, Trigger>> kButtons = Map.ofEntries(
        Map.entry("a", CommandXboxController::a),
        Map.entry("b", CommandXboxController::b),
        Map.entry("x", CommandXboxController::x),
        Map.entry("y", CommandXboxController::y),
        Map.entry("leftBumper", CommandXboxController::leftBumper),
        Map.entry("rightBumper", CommandXboxController::rightBumper),
        Map.entry("leftTrigger", CommandXboxController::leftTrigger),
        Map.entry("rightTrigger", CommandXboxController::rightTrigger),
        Map.entry("back", CommandXboxController::back),
        Map.entry("start", CommandXboxController::start),
        Map.entry("leftStick", CommandXboxController::leftStick),
        Map.entry("rightStick", CommandXboxController::rightStick),
        Map.entry("povUp", CommandXboxController::povUp),
        Map.entry("povDown", CommandXboxController::povDown),
        Map.entry("povLeft", CommandXboxController::povLeft),
        Map.entry("povRight", CommandXboxController::povRight)
    );

    /**
     * Sections of a controller, mapped to the modifier button that must be held.
     * "buttons" has no modifier. Modifier buttons can't be bound on their own.
     */
    private static final Map<String, String> kLayers = new LinkedHashMap<>();
    static {
        kLayers.put("buttons", null);
        kLayers.put("withBack", "back");
        kLayers.put("withStart", "start");
    }

    /** Axis names usable in a "drive" section, mapped to the matching controller axis. */
    private static final Map<String, ToDoubleFunction<CommandXboxController>> kAxes = Map.of(
        "leftX", CommandXboxController::getLeftX,
        "leftY", CommandXboxController::getLeftY,
        "rightX", CommandXboxController::getRightX,
        "rightY", CommandXboxController::getRightY,
        "leftTrigger", CommandXboxController::getLeftTriggerAxis,
        "rightTrigger", CommandXboxController::getRightTriggerAxis
    );

    /** Words that say when an action runs, mapped to how the command is attached to the trigger. */
    private static final Map<String, BiConsumer<Trigger, Command>> kWhens = Map.of(
        "onPress", Trigger::onTrue,
        "onRelease", Trigger::onFalse,
        "whileHeld", Trigger::whileTrue,
        "toggleOnPress", Trigger::toggleOnTrue
    );

    private static final Set<String> kControllerKeys;
    static {
        Set<String> keys = new HashSet<>(Set.of("port", "drive"));
        keys.addAll(kLayers.keySet());
        kControllerKeys = Set.copyOf(keys);
    }
    private static final Set<String> kDriveKeys = Set.of("forward", "left", "rotate", "deadband");

    /** Allows // comments and trailing commas, and rejects a key that appears twice in one section. */
    private static final ObjectMapper kMapper = JsonMapper.builder()
        .enable(JsonReadFeature.ALLOW_JAVA_COMMENTS)
        .enable(JsonReadFeature.ALLOW_TRAILING_COMMA)
        .enable(StreamReadFeature.STRICT_DUPLICATE_DETECTION)
        .build();

    /** One stick or trigger axis, and whether to flip its sign. */
    record AxisSpec(String axis, boolean invert) {}

    /** How the drivetrain's default (teleop driving) command reads the sticks. */
    record DriveSpec(String controller, double deadband, AxisSpec forward, AxisSpec left, AxisSpec rotate) {}

    /**
     * One button binding. {@code modifier} is the button that must be held
     * (like "back"), or null for the "buttons" section.
     */
    record BindingSpec(String controller, String modifier, String button, String when, Action action, JsonNode params,
        String source) {}

    /** Everything read from controls.jsonc, already checked for mistakes. */
    record ControlConfig(Map<String, Integer> controllers, DriveSpec drive, List<BindingSpec> bindings) {}

    /**
     * Claims every input in a parsed config, without binding anything. The unit
     * tests use this to catch conflicts at build time, using the same checks
     * {@link #configure(File)} runs on the robot.
     *
     * @throws IllegalStateException if two bindings use the same physical input.
     */
    static void checkForConflicts(ControlConfig config) {
        BindingRegistry registry = new BindingRegistry();
        if (config.drive() != null) {
            claimDrive(config, config.drive(), registry);
        }
        for (BindingSpec binding : config.bindings()) {
            claimBinding(config, binding, registry);
        }
    }

    /** Drive axes are in use whatever modifiers are held, since driving never stops. */
    private static void claimDrive(ControlConfig config, DriveSpec drive, BindingRegistry registry) {
        int port = config.controllers().get(drive.controller());
        String where = drive.controller() + ".drive.";
        registry.claim(port, BindingRegistry.kAllLayers, drive.forward().axis(), where + "forward");
        registry.claim(port, BindingRegistry.kAllLayers, drive.left().axis(), where + "left");
        registry.claim(port, BindingRegistry.kAllLayers, drive.rotate().axis(), where + "rotate");
    }

    private static void claimBinding(ControlConfig config, BindingSpec binding, BindingRegistry registry) {
        registry.claim(config.controllers().get(binding.controller()), binding.modifier(), binding.button(), binding.source());
    }

    private void bindDrive(DriveSpec spec, CommandXboxController controller) {
        final var drive = new SwerveRequest.FieldCentric()
            .withDeadband(maxSpeed * spec.deadband())
            .withRotationalDeadband(maxAngularRate * spec.deadband())
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors

        // Note that X is defined as forward according to WPILib convention,
        // and Y is defined as to the left according to WPILib convention.
        drivetrain.setDefaultCommand(
            drivetrain.applyRequest(() ->
                drive.withVelocityX(readAxis(controller, spec.forward()) * maxSpeed)
                    .withVelocityY(readAxis(controller, spec.left()) * maxSpeed)
                    .withRotationalRate(readAxis(controller, spec.rotate()) * maxAngularRate)
            )
        );
    }

    private static double readAxis(CommandXboxController controller, AxisSpec spec) {
        double value = kAxes.get(spec.axis()).applyAsDouble(controller);
        return spec.invert() ? -value : value;
    }

    private void bindAction(BindingSpec binding, CommandXboxController controller) {
        // The binding's own modifier must be held, and every other modifier must not be.
        // That way "y" and "withBack: y" never fire at the same time.
        Trigger trigger = kButtons.get(binding.button()).apply(controller);
        for (String modifier : kLayers.values()) {
            if (modifier == null) {
                continue;
            }
            Trigger modifierHeld = kButtons.get(modifier).apply(controller);
            trigger = trigger.and(modifier.equals(binding.modifier()) ? modifierHeld : modifierHeld.negate());
        }
        kWhens.get(binding.when()).accept(trigger, binding.action().create(this, controller, binding.params()));
    }

    /**
     * Reads and checks a controls file without touching any robot hardware.
     * Problems with individual bindings are added to {@code errors}, and those
     * bindings are left out of the result.
     *
     * @throws IllegalArgumentException if the file can't be read, isn't valid JSON, or repeats a key.
     */
    static ControlConfig parse(File file, List<String> errors) {
        JsonNode root;
        try {
            root = kMapper.readTree(file);
        } catch (IOException e) {
            throw new IllegalArgumentException("Could not read controls file " + file + ": " + e.getMessage(), e);
        }
        if (root == null || !root.isObject()) {
            throw new IllegalArgumentException("Controls file " + file + " must contain a JSON object.");
        }
        checkKeys(root, Set.of("controllers"), "top level", errors);

        Map<String, Integer> controllers = new HashMap<>();
        List<BindingSpec> bindings = new ArrayList<>();
        DriveSpec drive = null;
        boolean driveFound = false;

        JsonNode controllersNode = root.path("controllers");
        if (!controllersNode.isObject() || controllersNode.isEmpty()) {
            errors.add("\"controllers\" must list at least one controller, like {\"driver\": {\"port\": 0}}.");
        } else {
            for (Map.Entry<String, JsonNode> entry : controllersNode.properties()) {
                String name = entry.getKey();
                JsonNode node = entry.getValue();
                if (!node.isObject()) {
                    errors.add(name + ": must be an object, like {\"port\": 0}.");
                    continue;
                }
                checkKeys(node, kControllerKeys, name, errors);

                int port = node.path("port").asInt(-1);
                if (!node.path("port").isInt() || port < 0 || port > 5) {
                    errors.add(name + ": needs a \"port\" from 0 to 5 (the USB slot in the Driver Station).");
                    continue;
                }
                controllers.put(name, port);

                if (node.has("drive")) {
                    if (driveFound) {
                        errors.add(name + ".drive: only one controller can have a \"drive\" section.");
                    } else {
                        driveFound = true;
                        drive = parseDrive(name, node.get("drive"), errors);
                    }
                }
                kLayers.forEach((layer, modifier) -> {
                    if (node.has(layer)) {
                        parseLayer(name, layer, modifier, node.get(layer), bindings, errors);
                    }
                });
            }
        }

        if (!driveFound) {
            errors.add("No controller has a \"drive\" section, so the robot can't be driven in teleop.");
        }
        return new ControlConfig(controllers, drive, bindings);
    }

    private static DriveSpec parseDrive(String controller, JsonNode node, List<String> errors) {
        String where = controller + ".drive";
        if (!node.isObject()) {
            errors.add(where + ": must be an object.");
            return null;
        }
        // A misspelled extra key is reported but doesn't stop driving from working.
        checkKeys(node, kDriveKeys, where, errors);

        boolean ok = true;
        double deadband = node.path("deadband").asDouble(-1);
        if (!node.path("deadband").isNumber() || deadband < 0 || deadband >= 1) {
            errors.add(where + ": \"deadband\" must be a number from 0 to just under 1, like 0.1.");
            ok = false;
        }
        AxisSpec forward = parseAxis(node.path("forward"), where + ".forward", errors);
        AxisSpec left = parseAxis(node.path("left"), where + ".left", errors);
        AxisSpec rotate = parseAxis(node.path("rotate"), where + ".rotate", errors);
        if (forward == null || left == null || rotate == null) {
            ok = false;
        }

        return ok ? new DriveSpec(controller, deadband, forward, left, rotate) : null;
    }

    /** Reads an axis like "leftY", or "-leftY" to flip its sign. */
    private static AxisSpec parseAxis(JsonNode node, String where, List<String> errors) {
        String text = node.asText().trim();
        boolean invert = text.startsWith("-");
        String axis = invert ? text.substring(1).trim() : text;
        if (!kAxes.containsKey(axis)) {
            errors.add(where + ": unknown axis \"" + text + "\". Choose from " + kAxes.keySet()
                + ", with a - in front to flip it, like \"-leftY\".");
            return null;
        }
        return new AxisSpec(axis, invert);
    }

    private static void parseLayer(String controller, String layer, String modifier, JsonNode node,
            List<BindingSpec> bindings, List<String> errors) {
        String layerPath = controller + "." + layer;
        if (!node.isObject()) {
            errors.add(layerPath + ": must be an object of buttons, like {\"a\": {\"whileHeld\": \"brake\"}}.");
            return;
        }
        for (Map.Entry<String, JsonNode> entry : node.properties()) {
            String button = entry.getKey();
            String where = layerPath + "." + button;
            if (kLayers.containsValue(button)) {
                errors.add(where + ": \"" + button + "\" is a modifier, so it can't be bound by itself. "
                    + "Put bindings that use it in its own section instead.");
            } else if (!kButtons.containsKey(button)) {
                errors.add(where + ": unknown button \"" + button + "\". Choose from " + kButtons.keySet() + ".");
            } else {
                BindingSpec binding = parseBinding(controller, modifier, button, entry.getValue(), where, errors);
                if (binding != null) {
                    bindings.add(binding);
                }
            }
        }
    }

    private static BindingSpec parseBinding(String controller, String modifier, String button, JsonNode node,
            String where, List<String> errors) {
        if (!node.isObject()) {
            errors.add(where + ": must be an object, like {\"whileHeld\": \"brake\"}.");
            return null;
        }

        List<String> whens = new ArrayList<>();
        node.fieldNames().forEachRemaining(key -> {
            if (kWhens.containsKey(key)) {
                whens.add(key);
            }
        });
        if (whens.size() != 1) {
            errors.add(where + ": needs exactly one of " + kWhens.keySet() + ", like {\"whileHeld\": \"brake\"}.");
            return null;
        }
        String when = whens.get(0);

        Action action = Action.fromJsonName(node.get(when).asText());
        if (action == null) {
            List<String> names = Arrays.stream(Action.values()).map(a -> a.jsonName).toList();
            errors.add(where + ": unknown action \"" + node.get(when).asText() + "\". Choose from " + names + ".");
            return null;
        }

        boolean ok = true;
        for (String param : action.requiredParams) {
            if (!node.path(param).isNumber()) {
                errors.add(where + ": action \"" + action.jsonName + "\" needs a number \"" + param + "\".");
                ok = false;
            }
        }
        // A misspelled extra key is reported but doesn't stop the binding from working.
        Set<String> allowed = new HashSet<>(action.requiredParams);
        allowed.add(when);
        checkKeys(node, allowed, where, errors);

        return ok ? new BindingSpec(controller, modifier, button, when, action, node, where) : null;
    }

    /** Flags misspelled or unexpected keys, which would otherwise be silently ignored. */
    private static void checkKeys(JsonNode node, Set<String> allowed, String where, List<String> errors) {
        node.fieldNames().forEachRemaining(key -> {
            if (!allowed.contains(key)) {
                errors.add(where + ": unexpected key \"" + key + "\". Allowed keys are " + allowed + ".");
            }
        });
    }

    /**
     * Every name a person can type in controls.jsonc: buttons, axes, whens and
     * actions. The unit tests check that the file's header comment lists them all.
     */
    static Set<String> allNames() {
        Set<String> names = new HashSet<>();
        names.addAll(kButtons.keySet());
        names.addAll(kAxes.keySet());
        names.addAll(kWhens.keySet());
        for (Action action : Action.values()) {
            names.add(action.jsonName);
            names.addAll(action.requiredParams);
        }
        return names;
    }
}
