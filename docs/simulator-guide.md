# Sakura2027 Robot Simulator Guide

*Last updated: 2026-12-01*

The simulator lets you run Sakura2027's robot code on your computer, with no robot. You drive a virtual swerve drivetrain around a field with a keyboard or Xbox controller. Use it to check commands, controls, autos and dashboards before you get time on the real robot.

This guide is for Ramen Robotics programmers. It assumes you can open the project in WPILib VS Code.

- [Part 1: How the simulator works](#part-1-how-the-simulator-works)
- [Part 2: How the drivetrain works with the simulator](#part-2-how-the-drivetrain-works-with-the-simulator)
- [Part 3: Using the simulator](#part-3-using-the-simulator)

## How the simulator works

The simulator has two layers. WPILib supplies a fake roboRIO and Driver Station. CTRE's Phoenix 6 library supplies fake motors and sensors. Neither layer models physics by itself, so every simulated mechanism needs some code that does.

### Layer 1: WPILib simulation

[build.gradle](../build.gradle) run via the "WPILib: Simulate Robot Code" palette option (Shift+Ctrl+P) turns on the simulation GUI and a simulated Driver Station. When you simulate the robot code:

- Your code runs in a normal Java program on your laptop. The roboRIO's hardware layer (the HAL) is swapped for a simulated one.
- `TimedRobot` still loops every 20 ms, and the `CommandScheduler` runs exactly as it does on the robot.
- The sim GUI is the Driver Station. You use it to pick Disabled, Teleop, Auto or Test, choose the alliance, and connect joysticks.
- NetworkTables still works, so AdvantageScope, Elastic and Shuffleboard can connect to `localhost`.

### Layer 2: Phoenix 6 device simulation

Our motors, encoders and gyro are made by a company called CTRE. Each one has a small computer inside running its own program, called *firmware*. In the simulator, a pretend version of each device runs that same firmware on your laptop. That includes the TalonFX motor controllers, the CANcoder wheel-angle sensors and the Pigeon2 gyro. Your code talks to them exactly as it would on the real robot.

**The catch:** a pretend motor controller has no actual motor plugged into it. Picture a TalonFX sitting on a desk with its motor unplugged. It can decide "I'm sending 6 volts to the motor," but nothing spins. Its encoder (the sensor that counts how far the motor has turned) would stay at 0 forever. The CANcoders and the gyro have the same problem: nothing is moving them.

So in the simulator, **our code has to play the part of the real world.** Every device has a `getSimState()` method for this. It only matters in simulation, and it works in two directions:

- **You read from it** what the motor controller is trying to do: `getMotorVoltage()` tells you how many volts it's sending.
- **You write into it** what the sensors should see: how far the motor has turned and how fast, which way a CANcoder is pointing, or which way the gyro is facing.

```java
var sim = armMotor.getSimState();
double volts = sim.getMotorVoltage();         // 1. "I'm sending 6 volts"
// 2. ...figure out how far 6 volts would move the arm...
sim.setRawRotorPosition(newRotorRotations);   // 3. now the encoder reads the new spot
```

Step 2, figuring out how far the arm would move, is the job of a physics model.

### The physics loop

A *physics model* is a bit of math, built into WPILib, that answers: "If I put this much voltage into this motor, attached to this gearbox and this arm, where will the arm be a moment from now?" WPILib has ready-made models for common mechanisms: `DCMotorSim`, `FlywheelSim`, `ElevatorSim` and `SingleJointedArmSim`.

Every simulated mechanism repeats the same three steps over and over. This is usually every 20 milliseconds, inside the subsystem's `simulationPeriodic()` method:

1. **Ask the motor controller** how many volts it's sending.
2. **Ask the physics model** where that voltage moves the mechanism in the next 20 ms.
3. **Tell the sensors** the new position and speed. Multiply by the gear ratio first, because the encoder measures the motor shaft, not the arm.

The next time your robot code reads a sensor, it sees the new position, and it reacts as if the mechanism really moved. That's the whole trick: it's like a video game, where the game engine decides where things move and the sensors just report what happened.

### Simulating a new motor subsystem

Take a TalonFX-driven arm, elevator, intake or shooter as an example:

1. **Write the subsystem normally.** Use the same TalonFX configs, control requests and sensor reads as on the real robot.
2. **Pick a physics model.**

   | Mechanism | WPILib model | Key inputs |
   | --- | --- | --- |
   | Roller, intake, generic spinner | `DCMotorSim` | motor type, gear ratio, moment of inertia |
   | Shooter flywheel | `FlywheelSim` | motor type, gear ratio, moment of inertia |
   | Elevator | `ElevatorSim` | carriage mass, drum radius, gear ratio, height limits |
   | Arm or pivot | `SingleJointedArmSim` | arm length, mass, gear ratio, angle limits, gravity on or off |

3. **Override `simulationPeriodic()`** in the subsystem. It only runs in simulation. In it:
   - call `talon.getSimState().setSupplyVoltage(RobotController.getBatteryVoltage())`
   - pass `simState.getMotorVoltage()` to the model and call `update(0.020)`
   - write `setRawRotorPosition(...)` and `setRotorVelocity(...)` using the model's mechanism output × gear ratio
4. **Match orientation.** If the real motor is inverted, set the sim state's `Orientation` to match. Otherwise the sim will run backwards from the robot.
5. **Show it.** Publish a `Mechanism2d` to SmartDashboard, the same way [Telemetry.java](../src/main/java/frc/robot/necessities/Telemetry.java) shows the swerve modules. AdvantageScope can also show it in 3D.

The physics constants don't need to be exact. Rough mass, length and gear ratio are enough to test command logic, limits and sequencing. They aren't good enough to tune final PID gains.

**Should we use an IO layer?** Many teams split each subsystem into an interface with a "real" and a "sim" implementation (the AdvantageKit pattern). [SwerveSubsystem.java](../src/main/java/frc/robot/subsystems/swerve/SwerveSubsystem.java) has a TODO saying it should work that way. With Phoenix 6 you can get by without it, because the same device objects work in both modes. The team should decide before writing many subsystems.

### Simulating vision

No camera exists in sim, so vision is faked. Sim keeps two poses:

- **Where the robot really is:** the "ground truth" pose. CTRE's swerve sim doesn't keep one for you (see the note below), so the vision sim has to track it.
- **Where the code thinks it is:** the odometry estimate.

A simulated camera works out which AprilTags would be visible from the true pose. It adds noise and delay, then sends a pose measurement to the drivetrain through `addVisionMeasurement`. Two options:

- **PhotonVision:** PhotonLib includes `VisionSystemSim` and `PhotonCameraSim`. They load the field's AprilTag layout, model each camera's position on the robot, field of view, noise and latency, and produce real `PhotonPipelineResult`s. Your vision code reads them the same way it would on the robot. This is the most complete option. It needs the PhotonLib vendordep.
- **Limelight:** There's no official Limelight simulator. A small sim-only class can do the same job. Each loop, it takes the true pose, adds random noise, and calls `drivetrain.addVisionMeasurement(pose, timestamp)`. It can skip the call when no tag would be in view.

With either option, vision code should call `addVisionMeasurement` on `SwerveSubsystem`. That method already converts the FPGA timestamp to CTRE's time base.

One catch: CTRE's swerve sim has no wheel slip, and its only pose is the odometry estimate, which never drifts. So vision fixes have nothing to correct, and there's no separate ground truth. To test vision, keep your own ground-truth pose in the vision sim. For example, integrate the robot speeds from `drivetrain.getState().Speeds`, or store the odometry pose plus a known offset. Then deliberately put the estimate off with `resetPose(...)`, and check that vision pulls it back to the truth.

## Part 2: How the drivetrain works with the simulator

The swerve drivetrain was generated by CTRE's Tuner X Swerve Project Generator, and it simulates itself. The only sim-specific code is one call to `startSimThread()`. Everything else runs the same code as the real robot.

![Swerve drive loop in simulation: Command, FieldCentric request and TalonFX firmware on the top row; the 4 ms sim thread, sensor sim states and odometry thread on the bottom row, with the gyro heading feeding back into the FieldCentric request](images/swerve-sim-loop.png)

The top row runs at the robot's 20 ms rate. The bottom row is the simulated hardware and odometry. The gyro heading feeds back into field-centric driving.

### Where the sim code lives

- [SwerveSubsystem.java](../src/main/java/frc/robot/subsystems/swerve/SwerveSubsystem.java) extends CTRE's `SwerveDrivetrain`, which contains the swerve physics model.
- Each constructor checks `Utils.isSimulation()` and, if true, calls `startSimThread()`.
- `startSimThread()` starts a `Notifier` that runs every **4 ms (250 Hz)**. That's five times faster than the 20 ms robot loop, so the PID loops behave more like they do on hardware. Each tick calls `updateSimState(dt, batteryVoltage)`.
- [SwerveConstants.java](../src/main/java/frc/robot/subsystems/swerve/SwerveConstants.java) has the constants the physics model uses. Some are used only in sim: `kSteerInertia` (0.01 kg·m²), `kDriveInertia` (0.035 kg·m²), and the steer and drive friction voltages (0.2 V each). The gear ratios (6.03:1 drive, 26:1 steer) and `kSpeedAt12Volts` (10.24 m/s) are used both in sim and on the robot.

### What `updateSimState` does on each tick

For each of the four modules:

1. Read the voltage the simulated TalonFX firmware is applying to the drive motor and to the steer motor.
2. Step a motor model for each, using inertia, gear ratio and friction voltage.
3. Write the new rotor positions and velocities into the TalonFX sim states, and the steer angle into the CANcoder sim state.

Then, for the whole robot:

4. Use swerve kinematics on the four module states to get the robot's rotation rate, and add it to the Pigeon2's simulated yaw.

### How the robot's position is worked out

`SwerveDrivetrain` runs its own odometry thread in the background. It reads the simulated encoders and gyro exactly as it would read real ones, and updates a pose estimator. In sim, that odometry is the robot's only position. Nothing else simulates the robot moving across the field.

### One drive command, end to end

1. A command, such as the joystick default command in [RobotContainer.java](../src/main/java/frc/robot/necessities/RobotContainer.java) or [MoveForwardCommand](../src/main/java/frc/robot/commands/MoveForwardCommand.java), calls `drivetrain.applyRequest(...)`. That calls `setControl(SwerveRequest)` every loop.
2. `SwerveRequest.FieldCentric` turns the field-relative X/Y speeds into robot-relative speeds. It uses the gyro heading and the operator perspective (blue alliance = 0°, red alliance = 180°), which `periodic()` sets from the alliance color.
3. Kinematics turns those speeds into four module targets (wheel angle and speed). Any speed above `kSpeedAt12Volts` is scaled down.
4. Each module's steer motor runs a position loop to reach its angle. Each drive motor, in `OpenLoopVoltage` mode, applies speed ÷ `kSpeedAt12Volts` × 12 V.
5. In sim, the 4 ms physics thread turns those voltages into encoder and gyro motion. Odometry picks it up, and telemetry publishes it.

### What the drivetrain sim does and doesn't model

| Modeled | Not modeled |
| --- | --- |
| Motor response, gearing, rotor inertia, friction | Robot mass, so the robot can accelerate unrealistically fast |
| Real Phoenix firmware control loops and your gains | Wheel slip, carpet, collisions with walls or game pieces |
| Steer angle and module kinematics | Battery sag; voltage stays at 12 V unless you add `BatterySim` |
| Gyro yaw from module motion | CAN IDs, wiring, and wrong inversions or encoder offsets |

If something works in sim, the command logic, control math and field-centric math are right ... but don't assume the bot will do what you want it to until you've tested it on the bot, because sim won't tell you whether the real robot is wired and calibrated correctly (for example)

## Part 3: Using the simulator

Launch the sim, connect a controller, enable Teleop, and watch the robot on a field view.

### Start it

1. Open the project in WPILib VS Code.
2. Press **Ctrl+Shift+P** and run **WPILib: Simulate Robot Code**. When it asks, tick **Sim GUI** and press OK. From a terminal, `./gradlew simulateJava` does the same thing.
3. The first build takes a while. When it's done, the Robot Simulation window opens.

#### Sim GUI or Use Real Driver Station?

The launch prompt shows two checkboxes, and you can tick both. For everyday coding and testing, tick only **Sim GUI**.

- **Sim GUI** opens the simulation window. It's where you watch the field and robot state, assign joysticks, use the keyboard as a joystick, and choose Disabled, Teleop or Auto. Always tick it. Without it, you can't see what's going on unless you connect AdvantageScope or another dashboard.
- **Use Real Driver Station** lets the regular FRC Driver Station program connect to the simulated robot, just as it would connect to the real one. ([build.gradle](../build.gradle) enables this with `wpi.sim.addDriverstation()`.) With it ticked:
  - The FRC Driver Station controls enabling and disabling, the robot mode, the alliance and the joysticks. The sim GUI's own driver station controls stop taking effect.
  - You can't use the keyboard as a joystick, because that's a sim GUI feature. You need a real controller.
  - You need the FRC Driver Station installed. It comes with the NI FRC Game Tools, which only run on Windows.

Tick both when you want:

- **Driver practice:** drivers use the same app, buttons and controller setup they'll have at competition.
- **Match timing:** the Driver Station's Practice mode runs auto, a pause and then teleop on a timer.
- **Controller checks:** you can confirm a controller appears in the same USB slot it will use at competition.

To use breakpoints, start the sim in debug mode from VS Code's Run and Debug panel. While the code is paused on a breakpoint, simulated time keeps running.

### Connect a controller

In the sim GUI, drag a device from **System Joysticks** onto slot **0** in the **Joysticks** panel. The code reads a `CommandXboxController` on port 0.

- **An Xbox controller** gives you every control. The project already remembers one XInput gamepad, so it may connect by itself.
- **Keyboard 0** works with no hardware, but you can't rotate the robot (see below). The sim window has to have focus for keys to register.

### Drive it

In **Robot State**, click **Teleoperated**. While the robot is disabled, the drivetrain idles and won't respond.

| Action | Xbox controller | Keyboard 0 |
| --- | --- | --- |
| Drive (field-centric) | Left stick | W / A / S / D |
| Rotate | Right stick X | not available |
| Brake (wheels in an X) | Hold A | Hold Z |
| Point wheels toward left stick | Hold B | Hold X |
| Slow move forward / back / left / right, 2 s | D-pad up / down / left / right | Numpad 8 / 2 / 4 / 6 |
| Reset field-centric heading | Left bumper | not available |
| SysId tests | Back or Start + X or Y | not available |

Rotation isn't on the keyboard because it reads the right stick (axis 4), and Keyboard 0 only has three axes. To add rotation, give Keyboard 0 more axes in the sim GUI. The settings are saved in [simgui-ds.json](../simgui-ds.json).

**Autonomous:** click **Autonomous** to run the current auto. It resets the heading, drives forward at 0.5 m/s for 5 s, then idles.

**Alliance:** change the alliance station in the sim GUI's FMS/DS panel *while disabled*. Red alliance flips field-centric "forward" by 180°. The drivetrain only re-reads the alliance while disabled.

### Watch it

- **Field view in the sim GUI:** open the **NetworkTables** menu and choose **Pose**. It shows the robot on a 2D field.
- **Module views:** `Module 0` to `Module 3` under SmartDashboard show each wheel's angle and speed.
- **AdvantageScope (recommended):** connect to the simulator. Plot `DriveState/Pose` on a 2D or 3D field. In the Swerve tab, compare `DriveState/ModuleStates` (actual) with `DriveState/ModuleTargets` (requested). If those two disagree, the steer or drive control is the problem.
- **Logs:** `SignalLogger` writes a `.hoot` log in sim too. Open it in Tuner X or AdvantageScope after a run.

### Typical workflow for a new command

1. Write the command, such as [MoveForwardCommand](../src/main/java/frc/robot/commands/MoveForwardCommand.java).
2. Bind it to a button in [RobotContainer.java](../src/main/java/frc/robot/necessities/RobotContainer.java), or make it the auto.
3. Run the sim and trigger it. Check that the robot moves the right way, the right distance, and stops when the command ends or is interrupted.
4. Switch alliance and test again, to check field-centric behavior from both sides.
5. Then test on the real robot, at low speed first.

### Common gotchas

- **Nothing moves:** the robot isn't enabled, nothing is in joystick slot 0, or the sim window doesn't have keyboard focus.
- **Robot drives the wrong way on Red:** this is expected. Field-centric forward always points away from your own alliance wall.
- **The robot looks too fast or too responsive:** the sim has no robot mass. Don't use it to judge acceleration or driver feel.
- **Odometry is perfect:** the sim has no wheel slip, so the pose never drifts. It won't show the drift you'll see on carpet.
- **Works in sim, fails on the robot:** check CAN IDs, motor inversions and CANcoder offsets in [SwerveConstants.java](../src/main/java/frc/robot/subsystems/swerve/SwerveConstants.java). Sim can't check any of these.
