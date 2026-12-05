package frc.robot.commands;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.swerve.SwerveSubsystem;

import static edu.wpi.first.units.Units.*;
import frc.robot.general.Vector2;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

/** Field-centric move backwards for a fixed time. */
public class MoveWithVector {
    /** 
     * Returns a Command that moves us backwards (field-centric). 
     * 
     * @param swerve The swerve drivetrain.
     * @param speed The linear speed in meters per second.
     * @param displacement The desired displacement in meters.
    */
    public static Command create(
        SwerveSubsystem swerve, double speed, Vector2 displacement) {
        
        /* Setting up bindings for necessary control of the swerve drive platform */
        final SwerveRequest.FieldCentric driveRequest = new SwerveRequest.FieldCentric()
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors
        
        double commandTime = displacement.getMagnitude() / speed;
        if (commandTime > 5.0) {
            DriverStation.reportWarning("Attempted to move with a vector and speed that would take longer than 5 seconds.", null);
        }

        Vector2 direction = displacement.getDirection();
        
        // Move in the desired direction. +X is away from the alliance wall, +Y is to the left.
        return swerve.applyRequest(() ->
                driveRequest.withVelocityX(MetersPerSecond.of(direction.getX() * speed))
                    .withVelocityY(MetersPerSecond.of(direction.getY() * speed)) // Back is -X
                    .withRotationalRate(RadiansPerSecond.of(0))
            )
            .withTimeout(commandTime)

            // finallyDo ensures motors are stopped even if command is cancelled.
            .finallyDo(() -> swerve.setControl(
                driveRequest.withVelocityX(MetersPerSecond.of(0))
                    .withVelocityY(MetersPerSecond.of(0))
                    .withRotationalRate(RadiansPerSecond.of(0))
            ));
    }
}
