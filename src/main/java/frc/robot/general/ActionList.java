package frc.robot.general;

import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;

import com.fasterxml.jackson.databind.JsonNode;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

/**
 * The list of actions that buttons can run, filled in by
 * {@link ControlActions#defineActions(ActionList)}. You shouldn't need to edit
 * this file; add actions in ControlActions.java instead.
 */
public final class ActionList {
    /** Builds the command for one action. Written as a lambda: {@code ctx -> someCommand}. */
    @FunctionalInterface
    public interface Factory {
        Command create(Context ctx);
    }

    /** One action: its name in controls.jsonc, the numbers it needs, and how to build its command. */
    record Definition(String name, List<String> settings, Factory factory) {}

    private final Map<String, Definition> definitions = new LinkedHashMap<>();

    /** Adds an action that needs no numbers from controls.jsonc. */
    public void add(String name, Factory factory) {
        add(name, List.of(), factory);
    }

    /**
     * Adds an action that needs numbers from controls.jsonc. Every binding of
     * this action must give each listed setting, and {@link Context#number}
     * can only read listed settings.
     */
    public void add(String name, List<String> settings, Factory factory) {
        if (definitions.containsKey(name)) {
            throw new IllegalStateException("Action \"" + name + "\" is defined twice in ControlActions.java.");
        }
        definitions.put(name, new Definition(name, List.copyOf(settings), factory));
    }

    /** The action with this name, or null if there isn't one. */
    Definition get(String name) {
        return definitions.get(name);
    }

    /** Every action name, in the order they were added. */
    Set<String> names() {
        return definitions.keySet();
    }

    /** What an action's lambda can use while building its command. */
    public static final class Context {
        private final Definition definition;
        private final JsonNode binding;
        private final CommandXboxController controller;

        Context(Definition definition, JsonNode binding, CommandXboxController controller) {
            this.definition = definition;
            this.binding = binding;
            this.controller = controller;
        }

        /** The controller the button is on, for actions that read its sticks. */
        public CommandXboxController controller() {
            return controller;
        }

        /**
         * A number from this binding in controls.jsonc, like {@code ctx.number("seconds")}.
         *
         * @throws IllegalStateException if the action didn't list this setting when it was added.
         */
        public double number(String setting) {
            if (!definition.settings().contains(setting)) {
                throw new IllegalStateException("Action \"" + definition.name() + "\" reads \"" + setting
                    + "\", but only lists " + definition.settings() + ". Add it to the action's List.of(...) "
                    + "in ControlActions.java, or fix the spelling.");
            }
            return binding.get(setting).asDouble();
        }
    }
}
