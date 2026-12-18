# Configuring the Robot's Controls

Every button, stick and trigger on the robot's controllers is set up in one file:

**[src/main/deploy/controls.jsonc](../src/main/deploy/controls.jsonc)**

If you want to change what a button does, that's the only file you edit. Don't add button bindings in Java code. If controls are set up in two places, someone will eventually change one without noticing the other.

**Adding a new control for the first time?** Follow [adding-a-control.md](adding-a-control.md), a step-by-step example from writing the command to testing it in the simulator. This page is the reference for every option.

## A quick look at the file

Here's a cut-down version of what's in the file:

```jsonc
{
  "controllers": {
    "driver": {
      "port": 0,

      "drive": {
        "forward": "-leftY",
        "left": "-leftX",
        "rotate": "-rightX",
        "deadband": 0.1
      },

      "buttons": {
        "a":     { "whileHeld": "brake" },
        "povUp": { "onPress": "moveForward", "speedFraction": 0.1, "seconds": 2 }
      },

      "withBack": {
        "y": { "whileHeld": "sysIdDynamicForward" }
      }
    }
  }
}
```

Read it from the outside in:

- **`"driver"`** is a name we picked for this controller. **`"port": 0`** means it's the controller in USB slot 0 in the Driver Station.
- **`"drive"`** says which sticks drive the robot.
- **`"buttons"`** lists what each button does. Each line is one button: `"a": { "whileHeld": "brake" }` means "while A is held down, brake."
- **`"withBack"`** lists what buttons do while **Back** is held down. More on this below.

The file is JSON, with one extra: you can write `// comments` to explain things. The `.jsonc` ending tells VS Code to allow them.

Don't put a comma after the last item in a list. The robot accepts it, but VS Code shows a "Trailing comma" warning.

## Changing what a button does

Say you want the **X** button to brake instead of **A**.

1. Open `controls.jsonc` and find the `"buttons"` section for the right controller.
2. Find the line for `"a"` and change `"a"` to `"x"`.
3. Check your change (see [Checking your change](#checking-your-change)).

Each button can only appear **once** in each section. If you add a second `"x"` line, the build fails with an error like `Duplicate field 'x'`. That's on purpose, so nobody accidentally overrides a button that's already in use. If the button you want is taken, decide which action should win, and move or delete the other one.

## Button combos: Back and Start

The Xbox controller doesn't have enough buttons for everything, so **Back** and **Start** work like the Shift key on a keyboard. Holding Back gives every other button a second job.

```jsonc
"buttons": {
  "y": { "whileHeld": "brake" }               // Y on its own
},
"withBack": {
  "y": { "whileHeld": "sysIdDynamicForward" } // Back + Y
},
"withStart": {
  "y": { "whileHeld": "sysIdQuasistaticForward" } // Start + Y
},
```

The rules:

- Bindings in **`"buttons"`** only work when Back and Start are **not** held.
- Bindings in **`"withBack"`** only work while **Back** is held (and Start isn't).
- Bindings in **`"withStart"`** only work while **Start** is held (and Back isn't).
- **Back and Start can't do anything by themselves.** Putting `"back"` in a section is an error.

So the same button can safely do different things in each section, and they never fire at the same time. To use a combo, hold Back or Start first, then press the other button.

## When an action runs

Each button line has exactly one of these words. It says *when* the action happens.

| Word | What it does | Good for |
| --- | --- | --- |
| `whileHeld` | Runs while you hold the button, and stops when you let go | Brake, aiming, running an intake |
| `onPress` | Starts once when you press the button, then runs until it finishes by itself | Short moves, resetting the heading |
| `onRelease` | Starts once when you let go of the button | Rarely needed |
| `toggleOnPress` | First press starts it, next press stops it | Things you turn on and off, like a light |

## Button names

| Name | Button |
| --- | --- |
| `a`, `b`, `x`, `y` | The four face buttons |
| `leftBumper`, `rightBumper` | The bumpers above the triggers |
| `leftTrigger`, `rightTrigger` | The triggers, counted as "pressed" when squeezed past halfway |
| `leftStick`, `rightStick` | Pressing a stick straight down (clicking it) |
| `povUp`, `povDown`, `povLeft`, `povRight` | The D-pad |
| `back`, `start` | Modifiers only. Use the `withBack` and `withStart` sections instead. |

Capitals matter: `leftBumper` works, but `leftbumper` doesn't.

## Actions

An action is something the robot does. Put its name after the "when" word. Here are the main ones; the full list is in `defineActions` in [ControlActions.java](../src/main/java/frc/robot/general/ControlActions.java). If you type a name that doesn't exist, the error message lists every action.

| Action | What it does | Extra settings |
| --- | --- | --- |
| `brake` | Turns the wheels into an X so the robot is hard to push | none |
| `pointWheelsAtLeftStick` | Points all four wheels the way the left stick points | none |
| `seedFieldCentric` | Makes the direction the robot is facing right now count as "forward" | none |
| `moveForward`, `moveBack`, `moveLeft`, `moveRight` | Drives in that direction (field-centric) for a set time | `speedFraction`, `seconds` |
| `sysIdDynamicForward`, `sysIdDynamicReverse`, `sysIdQuasistaticForward`, `sysIdQuasistaticReverse` | Drivetrain tuning tests. Run each one once per log. | none |

Some actions need extra settings, written on the same line:

```jsonc
"povUp": { "onPress": "moveForward", "speedFraction": 0.1, "seconds": 2 },
```

- **`speedFraction`** is a fraction of top speed: `0.1` means 10%, `0.5` means half speed.
- **`seconds`** is how long to move.

## The drive section

This sets up normal driving with the sticks:

```jsonc
"drive": {
  "forward": "-leftY",
  "left": "-leftX",
  "rotate": "-rightX",
  "deadband": 0.1
},
```

- **`forward`**, **`left`** and **`rotate`** each name a stick axis: `leftX`, `leftY`, `rightX` or `rightY`. You can also use `leftTrigger` or `rightTrigger`, which go from 0 to 1.
- **A `-` in front flips the axis.** Pushing a stick *up* gives a negative number, so forward uses `-leftY` to make "up" mean "drive forward."
- **`deadband`** ignores tiny stick movements, so the robot doesn't creep when nobody is touching the sticks. `0.1` ignores the first 10% of stick travel.

Only one controller can have a `"drive"` section.

## The operator controller

Many teams have a second driver, called the operator, who runs the mechanisms. The file already has an empty `"operator"` entry on port 1, ready for bindings:

```jsonc
"operator": {
  "port": 1,
  "buttons": {
    // "a": { "whileHeld": "runIntake" }
  },
  "withBack": {},
  "withStart": {}
}
```

Add operator bindings the same way as the driver's. They work independently: if the driver holds Back, only the driver's buttons switch to `withBack`. Don't add a `"drive"` section here, because only one controller can drive.

The port is the USB slot in the Driver Station: 0 is the first controller, 1 the second, and so on. To add a third controller, add another entry like this one with `"port": 2`.

## Checking your change

**1. Run the tests.** In VS Code, press **Ctrl+Shift+P** and run **WPILib: Test Robot Code**. A test reads `controls.jsonc` and fails if anything is wrong. The error tells you exactly where, for example:

```
driver.buttons.aa: unknown button "aa". Choose from [a, b, x, y, leftBumper, ...]
driver.withBack.y: unknown action "sysIdDynamicFwd". Choose from [moveForward, ...]
```

**2. Try it in the simulator.** Run **WPILib: Simulate Robot Code** and press the button. See [simulator-guide.md](simulator-guide.md) for how to connect a controller.

**What if a mistake reaches the robot anyway?**

- **A mistake in one button:** that button is skipped and an error appears in the Driver Station console. Every other control still works.
- **A broken file:** for example, a missing bracket, a missing quote, or the same button twice in one section. The robot code stops at startup with an error that gives the line number. Fix the file and deploy again.
- **One physical input used twice:** for example, two controllers set to the same port that both use `a`, or a trigger that drives the robot and is also bound as a button. The robot code stops at startup with an error naming both places, like `"a" on port 0 is bound twice: by driver.buttons.a and by operator.buttons.a`.

## Adding a new action

The JSON file can only use actions that already exist in code. To make a new one, a programmer adds one line to `defineActions` in [ControlActions.java](../src/main/java/frc/robot/general/ControlActions.java). That's the only Java file you need to edit for controls. For example:

```java
// No extra settings:
actions.add("seedFieldCentric", ctx -> drivetrain.runOnce(drivetrain::seedFieldCentric));

// Needs numbers from controls.jsonc:
actions.add("moveForward", List.of("speedFraction", "seconds"), ctx ->
    MoveForwardCommand.create(drivetrain, maxSpeed * ctx.number("speedFraction"), ctx.number("seconds")));
```

- **The first part, `"seedFieldCentric"`,** is the name you use in `controls.jsonc`.
- **`List.of(...)`** lists the numbers the action needs. The robot won't accept a binding for that action unless every listed setting is there.
- **The lambda (`ctx -> ...`) returns the command to run.** Read a setting with `ctx.number("seconds")`. If the action needs the controller's sticks, use `ctx.controller()`.
- **A setting must be listed before it can be read.** If you read `ctx.number("secods")` by mistake, the robot stops at startup with an error naming the misspelled setting.

Actions reach subsystems through `robot`, like `robot.drivetrain`. A new subsystem only needs to be a `public final` field in `RobotContainer`, next to `drivetrain`; then actions can use it as `robot.intake` (or whatever you named it). The easiest way to start a new action is to copy the closest existing one in `defineActions`.

Commands are easiest to use when each subsystem has methods that return them, like `intake.run()`. Then each action is one short line.

After adding it, bind it to a button in `controls.jsonc`. The ACTIONS list at the top of `controls.jsonc` and the [Actions](#actions) table above only show examples, so you don't have to update them, though it helps if the new action is one people will use often.

## Common mistakes

| Mistake | What happens | Fix |
| --- | --- | --- |
| Same button twice in one section | Build fails: `Duplicate field` | Keep one, move the other to a different button or section |
| Two controllers with the same `port` both using a button | Build fails: `is bound twice` | Give each controller its own port |
| Using a trigger or stick in `drive` and also as a button | Build fails: `is bound twice` | Pick a different button for the action |
| Wrong capitals, like `"A"` or `"leftbumper"` | `unknown button` error | Use the exact names from the [Button names](#button-names) table |
| Putting `"back"` or `"start"` in a section | `is a modifier` error | Use the `withBack` or `withStart` section instead |
| Leaving out the "when" word, like `{ "action": "brake" }` | `needs exactly one of` error | Write `{ "whileHeld": "brake" }` |
| Missing `"seconds"` on a move | `needs a number "seconds"` error | Add `"seconds": 2` |
| Writing `"0.1"` with quotes for a number | `needs a number` error | Write numbers without quotes: `0.1` |
| Robot drives backwards when you push forward | Not an error, but wrong | Add or remove the `-` in front of the axis |
