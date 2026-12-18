package frc.robot.general;

import static org.junit.jupiter.api.Assertions.*;

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;

import edu.wpi.first.wpilibj2.command.Commands;

/** Checks controls.jsonc, so a typo fails the build instead of showing up on the robot. */
class ControlSetupTest {
    private static final File kRealControlsFile = new File("src/main/deploy/" + ControlSetup.kControlsFileName);

    /** A valid drive section, so tests can focus on the buttons. */
    private static final String kDrive =
        "\"drive\": { \"forward\": \"-leftY\", \"left\": \"-leftX\", \"rotate\": \"-rightX\", \"deadband\": 0.1 },";

    /**
     * The real action list. No drivetrain is needed: defining actions only
     * records their names and settings, and parsing never runs them.
     */
    private static final ActionList kActions = new ActionList();
    static {
        new ControlActions(null).defineActions(kActions);
    }

    @TempDir
    Path tempDir;

    private static ControlSetup.ControlConfig parse(File file, List<String> errors) {
        return ControlSetup.parse(file, kActions, errors);
    }

    @Test
    void readingAnUnlistedSettingGivesAClearError() throws IOException {
        ActionList actions = new ActionList();
        actions.add("wait", List.of("seconds"), ctx -> Commands.waitSeconds(ctx.number("secods")));
        ActionList.Definition wait = actions.get("wait");
        JsonNode binding = new ObjectMapper().readTree("{ \"onPress\": \"wait\", \"seconds\": 2 }");

        IllegalStateException e = assertThrows(IllegalStateException.class,
            () -> wait.factory().create(new ActionList.Context(wait, binding, null)));
        assertTrue(e.getMessage().contains("reads \"secods\""), e.getMessage());
    }

    @Test
    void sameActionNameTwiceThrows() {
        ActionList actions = new ActionList();
        actions.add("brake", ctx -> Commands.none());
        IllegalStateException e = assertThrows(IllegalStateException.class,
            () -> actions.add("brake", ctx -> Commands.none()));
        assertTrue(e.getMessage().contains("defined twice"), e.getMessage());
    }

    @Test
    void realControlsFileHasNoErrors() {
        List<String> errors = new ArrayList<>();
        ControlSetup.ControlConfig config = parse(kRealControlsFile, errors);

        assertEquals(List.of(), errors);
        assertNotNull(config.drive());
        assertFalse(config.bindings().isEmpty());
        assertDoesNotThrow(() -> ControlSetup.checkForConflicts(config));
    }

    @Test
    void twoControllersOnTheSamePortCantBindTheSameButton() throws IOException {
        ControlSetup.ControlConfig config = parse(writeControls("""
            {
              "controllers": {
                "driver":   { "port": 0, %s "buttons": { "a": { "whileHeld": "brake" } } },
                "operator": { "port": 0, "buttons": { "a": { "onPress": "seedFieldCentric" } } },
              },
            }
            """.formatted(kDrive)), new ArrayList<>());

        IllegalStateException e = assertThrows(IllegalStateException.class, () -> ControlSetup.checkForConflicts(config));
        assertTrue(e.getMessage().contains("driver.buttons.a"), e.getMessage());
        assertTrue(e.getMessage().contains("operator.buttons.a"), e.getMessage());
    }

    @Test
    void twoControllersOnDifferentPortsCanBindTheSameButton() throws IOException {
        ControlSetup.ControlConfig config = parse(writeControls("""
            {
              "controllers": {
                "driver":   { "port": 0, %s "buttons": { "a": { "whileHeld": "brake" } } },
                "operator": { "port": 1, "buttons": { "a": { "onPress": "seedFieldCentric" } } },
              },
            }
            """.formatted(kDrive)), new ArrayList<>());

        assertDoesNotThrow(() -> ControlSetup.checkForConflicts(config));
    }

    @Test
    void driveAxisCantAlsoBeAButton() throws IOException {
        ControlSetup.ControlConfig config = parse(writeControls("""
            {
              "controllers": {
                "driver": {
                  "port": 0,
                  "drive": { "forward": "rightTrigger", "left": "-leftX", "rotate": "-rightX", "deadband": 0.1 },
                  "withBack": { "rightTrigger": { "whileHeld": "brake" } },
                },
              },
            }
            """), new ArrayList<>());

        IllegalStateException e = assertThrows(IllegalStateException.class, () -> ControlSetup.checkForConflicts(config));
        assertTrue(e.getMessage().contains("driver.drive.forward"), e.getMessage());
        assertTrue(e.getMessage().contains("driver.withBack.rightTrigger"), e.getMessage());
    }

    @Test
    void sameAxisCantDriveTwoDirections() throws IOException {
        ControlSetup.ControlConfig config = parse(writeControls("""
            {
              "controllers": {
                "driver": {
                  "port": 0,
                  "drive": { "forward": "-leftY", "left": "-leftY", "rotate": "-rightX", "deadband": 0.1 },
                },
              },
            }
            """), new ArrayList<>());

        IllegalStateException e = assertThrows(IllegalStateException.class, () -> ControlSetup.checkForConflicts(config));
        assertTrue(e.getMessage().contains("\"leftY\""), e.getMessage());
    }

    @Test
    void headerCommentListsEveryButtonAxisAndWhen() throws IOException {
        // Only look at the comment lines, so a name used in a binding doesn't count as documented.
        // Actions aren't checked: the header only lists a few as examples.
        String comments = Files.readAllLines(kRealControlsFile.toPath()).stream()
            .filter(line -> line.trim().startsWith("//"))
            .reduce("", (a, b) -> a + "\n" + b);
        List<String> missing = ControlSetup.fixedNames().stream()
            .filter(name -> !comments.matches("(?s).*\\b" + name + "\\b.*"))
            .sorted()
            .toList();

        assertEquals(List.of(), missing, "Add these to the comments at the top of " + kRealControlsFile);
    }

    @Test
    void sameButtonInDifferentSectionsIsAllowed() throws IOException {
        List<String> errors = new ArrayList<>();
        ControlSetup.ControlConfig config = parse(writeControls("""
            {
              "controllers": {
                "driver": {
                  "port": 0,
                  %s
                  "buttons":   { "y": { "whileHeld": "brake" } },
                  "withBack":  { "y": { "whileHeld": "sysIdDynamicForward" } },
                  "withStart": { "y": { "whileHeld": "sysIdQuasistaticForward" } },
                },
              },
            }
            """.formatted(kDrive)), errors);

        assertEquals(List.of(), errors);
        assertEquals(3, config.bindings().size());
        assertDoesNotThrow(() -> ControlSetup.checkForConflicts(config));
    }

    @Test
    void sameButtonTwiceInOneSectionThrows() throws IOException {
        File file = writeControls("""
            {
              "controllers": {
                "driver": {
                  "port": 0,
                  %s
                  "buttons": {
                    "a": { "whileHeld": "brake" },
                    "a": { "onPress": "seedFieldCentric" }
                  }
                }
              }
            }
            """.formatted(kDrive));

        IllegalArgumentException e = assertThrows(IllegalArgumentException.class,
            () -> parse(file, new ArrayList<>()));
        assertTrue(e.getMessage().contains("Duplicate field 'a'"), e.getMessage());
    }

    @Test
    void mistakesAreReportedAndSkipped() throws IOException {
        List<String> errors = new ArrayList<>();
        ControlSetup.ControlConfig config = parse(writeControls("""
            {
              "controllers": {
                "driver": {
                  "port": 0,
                  %s
                  "buttons": {
                    "a":        { "whileHeld": "brake" },
                    "aa":       { "whileHeld": "brake" },
                    "b":        { "whileHeld": "brakes" },
                    "x":        { "whenPressed": "brake" },
                    "y":        { "whileHeld": "brake", "onPress": "brake" },
                    "back":     { "whileHeld": "brake" },
                    "povUp":    { "onPress": "moveForward", "speedFraction": 0.1 },
                    "povDown":  { "onPress": "moveBack", "speedFraction": 0.1, "seconds": 2, "secs": 2 }
                  }
                }
              }
            }
            """.formatted(kDrive)), errors);

        // "a" is fine. "povDown" only has an extra key, so it's reported but kept. The rest are skipped.
        assertEquals(List.of("a", "povDown"), config.bindings().stream().map(b -> b.button()).toList());
        assertEquals(7, errors.size(), String.join("\n", errors));
        assertTrue(errors.get(0).contains("unknown button \"aa\""));
        assertTrue(errors.get(1).contains("unknown action \"brakes\""));
        assertTrue(errors.get(2).contains("needs exactly one of"));
        assertTrue(errors.get(3).contains("needs exactly one of"));
        assertTrue(errors.get(4).contains("\"back\" is a modifier"));
        assertTrue(errors.get(5).contains("needs a number \"seconds\""));
        assertTrue(errors.get(6).contains("unexpected key \"secs\""));
    }

    @Test
    void missingDriveIsReported() throws IOException {
        List<String> errors = new ArrayList<>();
        ControlSetup.ControlConfig config = parse(writeControls("""
            { "controllers": { "driver": { "port": 0 } } }
            """), errors);

        assertNull(config.drive());
        assertEquals(1, errors.size());
        assertTrue(errors.get(0).contains("\"drive\""));
    }

    @Test
    void invalidJsonThrows() throws IOException {
        File file = writeControls("{ \"controllers\": ");
        assertThrows(IllegalArgumentException.class, () -> parse(file, new ArrayList<>()));
    }

    private File writeControls(String json) throws IOException {
        Path path = tempDir.resolve(ControlSetup.kControlsFileName);
        Files.writeString(path, json);
        return path.toFile();
    }
}
