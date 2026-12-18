package frc.robot.general;

import java.util.ArrayList;
import java.util.List;
import java.util.Objects;

/**
 * Keeps track of which controller inputs are already in use, so the same
 * physical button can never be bound twice.
 * <p>
 * Inputs are tracked by USB port, not by controller name, so two controller
 * entries that point at the same port are still caught. This doesn't touch
 * any robot hardware, so the unit tests can run it too.
 */
final class BindingRegistry {
    /** Modifier for an input that is in use no matter which modifiers are held, like a drive stick. */
    static final String kAllLayers = "*";

    private record Claim(int port, String modifier, String input, String source) {}

    private final List<Claim> claims = new ArrayList<>();

    /**
     * Marks an input as used.
     *
     * @param port     USB port of the controller.
     * @param modifier Modifier button that must be held ("back"), null for none, or {@link #kAllLayers}.
     * @param input    Button or axis name, like "a" or "leftY".
     * @param source   Where this binding came from, used in the error message, like "driver.buttons.a".
     * @throws IllegalStateException if the input is already used with the same modifier.
     */
    void claim(int port, String modifier, String input, String source) {
        for (Claim existing : claims) {
            boolean sameLayer = Objects.equals(existing.modifier(), modifier)
                || kAllLayers.equals(existing.modifier())
                || kAllLayers.equals(modifier);
            if (existing.port() == port && existing.input().equals(input) && sameLayer) {
                throw new IllegalStateException("\"" + input + "\" on port " + port + " is bound twice: by "
                    + existing.source() + " and by " + source + ". Each input can only do one thing.");
            }
        }
        claims.add(new Claim(port, modifier, input, source));
    }
}
