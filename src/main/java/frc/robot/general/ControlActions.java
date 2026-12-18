package frc.robot.general;

import java.util.List;
import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.commands.MoveBackCommand;
import frc.robot.commands.MoveForwardCommand;
import frc.robot.commands.MoveLeftCommand;
import frc.robot.commands.MoveRightCommand;

/**
 * What each control does. Buttons are assigned in deploy/controls.jsonc; this
 * file says what each action name in that file actually runs.
 * <p>
 * To hook a button up to a new command:
 * <ol>
 *   <li>Add a line to {@link #defineActions} below. Copying the closest existing action is the easiest start.</li>
 *   <li>Bind a button to it in controls.jsonc.</li>
 * </ol>
 * Actions reach subsystems through {@code robot}, like {@code robot.drivetrain}.
 * A new subsystem only needs to be a public field in {@link RobotContainer}.
 * <p>
 * See docs/configuring-controls.md for more.
 */
public class ControlActions {
    /** The robot's subsystems and limits, like robot.drivetrain and robot.MaxSpeed. */
    private final RobotContainer robot;

    public ControlActions(RobotContainer robot) {
        this.robot = robot;
    }

    /**
     * Every action a button can run. Each one is a single {@code actions.add}:
     * <pre>
     * actions.add("name", ctx -> command);
     * actions.add("name", List.of("setting", ...), ctx -> command);   // needs numbers from controls.jsonc
     * </pre>
     * Inside the lambda, {@code ctx.number("setting")} reads a number from the
     * binding, and {@code ctx.controller()} is the controller the button is on.
     */
    void defineActions(ActionList actions) {
        // Wheels in an X so the robot is hard to push.
        actions.add("brake", ctx -> {
            final var brake = new SwerveRequest.SwerveDriveBrake();
            return robot.drivetrain.applyRequest(() -> brake);
        });

        // Wheels point wherever this controller's left stick points.
        actions.add("pointWheelsAtLeftStick", ctx -> {
            final var point = new SwerveRequest.PointWheelsAt();
            return robot.drivetrain.applyRequest(() ->
                point.withModuleDirection(new Rotation2d(-ctx.controller().getLeftY(), -ctx.controller().getLeftX())));
        });

        // The direction the robot faces now becomes "forward".
        actions.add("seedFieldCentric", ctx -> robot.drivetrain.runOnce(robot.drivetrain::seedFieldCentric));

        // Drive in one direction for a set time. "speedFraction" is a fraction of top speed.
        actions.add("moveForward", List.of("speedFraction", "seconds"), ctx ->
            MoveForwardCommand.create(robot.drivetrain, robot.MaxSpeed * ctx.number("speedFraction"), ctx.number("seconds")));
        actions.add("moveBack", List.of("speedFraction", "seconds"), ctx ->
            MoveBackCommand.create(robot.drivetrain, robot.MaxSpeed * ctx.number("speedFraction"), ctx.number("seconds")));
        actions.add("moveLeft", List.of("speedFraction", "seconds"), ctx ->
            MoveLeftCommand.create(robot.drivetrain, robot.MaxSpeed * ctx.number("speedFraction"), ctx.number("seconds")));
        actions.add("moveRight", List.of("speedFraction", "seconds"), ctx ->
            MoveRightCommand.create(robot.drivetrain, robot.MaxSpeed * ctx.number("speedFraction"), ctx.number("seconds")));

        // Drivetrain tuning (SysId). Run each test exactly once per log.
        actions.add("sysIdDynamicForward", ctx -> robot.drivetrain.sysIdDynamic(Direction.kForward));
        actions.add("sysIdDynamicReverse", ctx -> robot.drivetrain.sysIdDynamic(Direction.kReverse));
        actions.add("sysIdQuasistaticForward", ctx -> robot.drivetrain.sysIdQuasistatic(Direction.kForward));
        actions.add("sysIdQuasistaticReverse", ctx -> robot.drivetrain.sysIdQuasistatic(Direction.kReverse));
    }

    /**
     * Teleop driving, set up from the "drive" section of controls.jsonc. Each
     * stick value goes from -1 to 1, and is already flipped if the file says so.
     */
    void driveWith(DoubleSupplier forward, DoubleSupplier left, DoubleSupplier rotate, double deadband) {
        final double maxSpeed = robot.MaxSpeed;
        final double maxAngularRate = robot.MaxAngularRate;
        final var drive = new SwerveRequest.FieldCentric()
            .withDeadband(maxSpeed * deadband)
            .withRotationalDeadband(maxAngularRate * deadband)
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors

        // Note that X is defined as forward according to WPILib convention,
        // and Y is defined as to the left according to WPILib convention.
        robot.drivetrain.setDefaultCommand(
            robot.drivetrain.applyRequest(() ->
                drive.withVelocityX(forward.getAsDouble() * maxSpeed)
                    .withVelocityY(left.getAsDouble() * maxSpeed)
                    .withRotationalRate(rotate.getAsDouble() * maxAngularRate)
            )
        );
    }
}
