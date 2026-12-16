package frc.robot.commands;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.swerve.SwerveSubsystem;

import static edu.wpi.first.units.Units.*;
import frc.robot.general.Vector2;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

/** Field-centric move using a Vector2 to roughly request desired total movement in meters. */
public class MoveWithVector {
    /** 
     * Returns a Command that moves us to a position based on a vector and a speed.
     * +X is forward, +Y is left.
     * 
     * @param swerve The swerve drivetrain.
     * @param speed The linear speed in meters per second.
     * @param displacement The desired displacement in meters.
    */
    public static Command create(
        SwerveSubsystem swerve, double speed, Vector2 displacement) {
        
        if (displacement.getMagnitude()==0) {
            DriverStation.reportError("Tried to move with a vector of zero!", true);
            return Commands.none();
        }
        if (speed == 0) {
            DriverStation.reportError("Tried to move with a speed of zero!", true);
            return Commands.none();
        }
        
        /* Setting up bindings for necessary control of the swerve drive platform */
        final SwerveRequest.FieldCentric driveRequest = new SwerveRequest.FieldCentric()
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors
        
        // BB: This assumes that acceleration is instant. Since acceleration depends on mass,
        // which will change as we construct the bot, I'm leaving this as a known bug for now.
        double commandTime = displacement.getMagnitude() / speed;
        if (commandTime > 5.0) {
            DriverStation.reportWarning("Attempted to move with a vector and speed that would take longer than 5 seconds.", false);
        } else if (commandTime < 0.5) {
            DriverStation.reportWarning("Attempted to move with a vector and speed that would take less than half a second!", false);
        }

        Vector2 direction = displacement.getDirection();
        // BB: Runs at return-time, not runtime. Don't know a good way to fix this, as making it part of the command is annoying.
        // Suggested fix, runOnce, expects a subsystem as an arg, and I don't think bypassing that is a good pattern to set.
        System.out.printf("displacement: (%f, %f),\n direction: (%f, %f), speed: %f\n", displacement.getX(), displacement.getY(), 
                direction.getX(), direction.getY(), speed);
        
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
