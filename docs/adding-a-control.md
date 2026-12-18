# Adding a Control: A Walkthrough

This guide walks through adding one new control from start to finish. By the end, pressing the **right bumper** on the driver's controller makes the robot **spin in place**. The number of turns and the spin speed are set in the controls file.

Each step links to [configuring-controls.md](configuring-controls.md) for the full details. You don't need to read that first.

There are three pieces, each in its own place:

| Piece | Where it lives | What it says |
| --- | --- | --- |
| The **command** | `src/main/java/frc/robot/commands/` | *How* the robot spins |
| The **action** | `ControlActions.java` | A name for the command, so the controls file can use it |
| The **binding** | `src/main/deploy/controls.jsonc` | *Which button* runs the action |

## Step 1: Check whether an action already exists

Open [ControlActions.java](../src/main/java/frc/robot/general/ControlActions.java) and look through `defineActions`. Each `actions.add("...")` line is an action you can bind right away.

If what you want is already there, skip to [Step 4](#step-4-bind-it-to-a-button). There's no `spinInPlace` yet, so we'll make one.

## Step 2: Write the command

A command is the code that actually moves the robot. Our commands live in `src/main/java/frc/robot/commands/`, and each one has a `create` method that returns a `Command`. Create a new file, `SpinInPlaceCommand.java`, next to `MoveForwardCommand.java`:

```java
package frc.robot.commands;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.swerve.SwerveSubsystem;

/** Spins the robot in place a set number of times. */
public class SpinInPlaceCommand {
    /**
     * Returns a Command that spins the robot in place, counterclockwise.
     *
     * @param swerve The swerve drivetrain.
     * @param turns How many full turns to make.
     * @param rotationsPerSecond How fast to spin, in full turns per second.
     */
    public static Command create(SwerveSubsystem swerve, double turns, double rotationsPerSecond) {
        if (rotationsPerSecond <= 0) {
            DriverStation.reportError("Tried to spin with a speed of zero or less!", true);
            return Commands.none();
        }

        final SwerveRequest.FieldCentric spin = new SwerveRequest.FieldCentric()
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

        // Time needed = turns / (turns per second).
        double seconds = turns / rotationsPerSecond;

        return swerve.applyRequest(() ->
                spin.withVelocityX(0)
                    .withVelocityY(0)
                    .withRotationalRate(RotationsPerSecond.of(rotationsPerSecond)))
            .withTimeout(seconds)
            // finallyDo makes sure the robot stops spinning, even if the command is interrupted.
            .finallyDo(() -> swerve.setControl(spin.withRotationalRate(0)));
    }
}
```

How it works:

- **It spins without moving.** Forward and sideways speeds are 0, and only the rotation speed is set.
- **It works out how long to spin.** One turn at 0.5 turns per second takes 2 seconds, so the command stops itself after `turns / rotationsPerSecond` seconds.
- **It always stops.** `finallyDo` runs when the command ends for any reason, including when another command interrupts it.

The robot won't make *exactly* the number of turns. It takes a moment to speed up and slow down, and this command doesn't measure the angle as it goes. It's close enough for a demo; a precise version would check the gyro.

## Step 3: Add the action

Now give the command a name that the controls file can use. In `ControlActions.java`, add these lines inside `defineActions`, after the other actions:

```java
// Spin in place a set number of times.
actions.add("spinInPlace", List.of("turns", "rotationsPerSecond"), ctx ->
    SpinInPlaceCommand.create(robot.drivetrain, ctx.number("turns"), ctx.number("rotationsPerSecond")));
```

Then add the import at the top of the file, next to the other command imports:

```java
import frc.robot.commands.SpinInPlaceCommand;
```

Reading the line piece by piece:

- **`"spinInPlace"`** is the action's name. It's what you'll type in `controls.jsonc`.
- **`List.of("turns", "rotationsPerSecond")`** lists the numbers this action needs. Any binding of `spinInPlace` must give both, or the tests will report it.
- **`ctx -> ...`** builds the command. It runs once, when the robot starts up.
- **`ctx.number("turns")`** reads a number from the binding. You can only read names you listed in `List.of(...)`, so a typo like `ctx.number("turn")` is caught with a clear error.
- **`robot.drivetrain`** is the drivetrain subsystem. Every subsystem is reached through `robot.`

An action that needs no numbers is even shorter, like `actions.add("brake", ctx -> ...)`. See [Adding a new action](configuring-controls.md#adding-a-new-action) for more examples.

## Step 4: Bind it to a button

Open [controls.jsonc](../src/main/deploy/controls.jsonc) and decide where the control goes:

1. **Which controller?** Spinning the whole robot is a driving job, so it goes on `"driver"`.
2. **Which section?** It should work with a single press, so it goes in `"buttons"`. Use `"withBack"` or `"withStart"` for controls that need Back or Start held as well (see [Button combos](configuring-controls.md#button-combos-back-and-start)).
3. **Is the button free?** Look through that section. `rightBumper` isn't used there yet.
4. **When should it run?** `onPress` starts it once and lets it finish by itself, which suits a spin. `whileHeld` would stop it as soon as you let go. (See [When an action runs](configuring-controls.md#when-an-action-runs).)

Add the line to the driver's `"buttons"` section:

```jsonc
"buttons": {
  "a":           { "whileHeld": "brake" },
  "b":           { "whileHeld": "pointWheelsAtLeftStick" },
  "leftBumper":  { "onPress": "seedFieldCentric" },
  "rightBumper": { "onPress": "spinInPlace", "turns": 1, "rotationsPerSecond": 0.5 },
  ...
}
```

Pressing the right bumper now makes one full turn, at half a turn per second.

The robot's top rotation speed is set in its bot config: 0.75 turns per second on the Waffle. Asking for more than the drivetrain can manage doesn't break anything, but the robot will turn slower than requested and won't complete all the turns.

## Step 5: Check your work

In VS Code, press **Ctrl+Shift+P** and run **WPILib: Test Robot Code**. This builds the code and checks `controls.jsonc`. If something's wrong, the error says exactly where:

| Error | What it means | Fix |
| --- | --- | --- |
| `cannot find symbol ... SpinInPlaceCommand` | Java can't find the command | Add the `import` line from Step 3 |
| `driver.buttons.rightBumper: unknown action "spinInPlce"` | The name in `controls.jsonc` doesn't match any action | Fix the spelling so it matches `actions.add("spinInPlace", ...)` exactly |
| `action "spinInPlace" needs a number "turns"` | The binding is missing a setting | Add `"turns": 1` to the binding |
| `Duplicate field 'rightBumper'` | That button is already used in this section | Pick another button or section |
| `"rightBumper" on port 0 is bound twice` | Another controller on the same port already uses that button | Pick another button, or give each controller its own port |

One mistake only shows up when the robot or simulator starts, not during the test: reading a number you didn't list. For example, `ctx.number("turn")` stops the robot code at startup with:

```
driver.buttons.rightBumper: Action "spinInPlace" reads "turn", but only lists [turns, rotationsPerSecond].
```

## Step 6: Try it in the simulator

1. Run **WPILib: Simulate Robot Code** and tick **Sim GUI**.
2. In the sim window, drag an **Xbox controller** from System Joysticks onto Joystick slot **0**.
3. In **Robot State**, click **Teleoperated**.
4. Press the **right bumper**. Watch the robot turn once on the field view.

The keyboard can't press the right bumper; **Keyboard 0** only has the A, B, X and Y buttons. To test from the keyboard, temporarily bind the action to `"x"` instead, which is the **C** key. Remember to change it back.

See [simulator-guide.md](simulator-guide.md) for more on the simulator.

## Step 7 (if needed): Using a new subsystem

Our example used the drivetrain, which already exists. If your command uses a new subsystem, like an intake:

1. **Add it to `RobotContainer`** as a `public final` field, next to `drivetrain`:

   ```java
   public final IntakeSubsystem intake = new IntakeSubsystem();
   ```

2. **Use it in your action** as `robot.intake`:

   ```java
   actions.add("runIntake", ctx -> robot.intake.run());
   ```

You don't need to change anything else, because `ControlActions` gets the whole `RobotContainer`.

**Tip:** actions are simplest when each subsystem has methods that return commands, like `intake.run()` or `intake.stop()`. Then each action is one short line.

## Checklist

- [ ] The command exists and builds
- [ ] One `actions.add(...)` line in `ControlActions.java`, with every number it reads listed in `List.of(...)`
- [ ] One binding in `controls.jsonc`, on a free button, with every listed number filled in
- [ ] **WPILib: Test Robot Code** passes
- [ ] Tried it in the simulator
