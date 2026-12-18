// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.general;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import frc.robot.general.Telemetry;

import frc.robot.general.bot_configurations.BotConfigInterface;
import frc.robot.general.bot_configurations.BotConfigSim;
import frc.robot.general.bot_configurations.BotConfigWaffle;

import frc.robot.subsystems.swerve.SwerveSubsystem;
import frc.robot.subsystems.swerve.constants.SwerveWaffleConstants;

public class RobotContainer {
    // Public so ControlActions can use them, like robot.MaxSpeed.
    public final double MaxSpeed = 1.0 * SwerveWaffleConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
    public final double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity

    /* Field-centric drive request used by the autonomous routine */
    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors

    private final Telemetry logger = new Telemetry(MaxSpeed);

    private final BotConfigInterface BotConfiguration = getBotConfiguration();

    // Subsystems are public so ControlActions can use them, like robot.drivetrain.
    // Add new subsystems here the same way.
    public final SwerveSubsystem drivetrain = BotConfiguration.createDrivetrain();

    public RobotContainer() {
        configureBindings();
    }

    private BotConfigInterface getBotConfiguration() {
        // TODO: Make sure you add a new bot config class for the comp bot and add an elif statement here using Mac Ids.
        if (RobotBase.isSimulation()) {
            return new BotConfigSim();
        } else {
            return new BotConfigWaffle();
        }
    }

    private void configureBindings() {
        // Hand-written: don't replace this file with generated code. All controller bindings come
        // from src/main/deploy/controls.jsonc, and the actions they run are in ControlActions.
        new ControlSetup(new ControlActions(this)).configure();

        // Idle while the robot is disabled. This ensures the configured
        // neutral mode is applied to the drive motors while disabled.
        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
            drivetrain.applyRequest(() -> idle).ignoringDisable(true)
        );

        drivetrain.registerTelemetry(logger::telemeterize);
    }

    public Command getAutonomousCommand() {
        // Simple drive forward auton
        final var idle = new SwerveRequest.Idle();
        return Commands.sequence(
            // Reset our field centric heading to match the robot
            // facing away from our alliance station wall (0 deg).
            drivetrain.runOnce(() -> drivetrain.seedFieldCentric(Rotation2d.kZero)),
            // Then slowly drive forward (away from us) for 5 seconds.
            drivetrain.applyRequest(() ->
                drive.withVelocityX(0.5)
                    .withVelocityY(0)
                    .withRotationalRate(0)
            )
            .withTimeout(5.0),
            // Finally idle for the rest of auton
            drivetrain.applyRequest(() -> idle)
        );
    }
}
