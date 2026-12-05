package frc.robot.subsystems.swerve;

import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;

import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.RobotController;
import frc.robot.subsystems.swerve.constants.SwerveWaffleConstants;

public class SwerveIOSim
    extends SwerveSubsystem {

    private static final double kSimLoopPeriod = 0.004; // 4 ms
    private Notifier m_simNotifier = null;
    private double m_lastSimTime;

    public SwerveIOSim(SwerveDrivetrainConstants drivetrainConstants) {
        super(
            drivetrainConstants, 
            // Currently, we use the Waffle constants since
            // we don't have a comp bot config to use instead.
            SwerveWaffleConstants.FrontLeft,
            SwerveWaffleConstants.FrontRight,
            SwerveWaffleConstants.BackLeft,
            SwerveWaffleConstants.BackRight
        );

        // Set up simulation.
        startSimThread();
    }

    /**
     * Set up Sim variables and start the Sim periodic function.
     * TODO: Do more research into how drivetrain simulation works
     */
    private void startSimThread() {
        m_lastSimTime = Utils.getCurrentTimeSeconds();

        // Notifiers take a Callable as input for their constructor.
        // They then can be told to run this Callable at a regular interval.
        m_simNotifier = new Notifier(() -> simPeriodic());
        // Run the periodic for sim at a faster rate so PID gains behave more reasonably.
        // This is what CTRE expects us to do, seemingly.
        m_simNotifier.startPeriodic(kSimLoopPeriod);
    }

    /**
     * The periodic function for sim. Seemingly a lot of the sim logic has
     * been built for us, but we update the state manually via this function.
     */
    private void simPeriodic() {
        final double currentTime = Utils.getCurrentTimeSeconds();
        double deltaTime = currentTime - m_lastSimTime;
        m_lastSimTime = currentTime;

        /* use the measured time delta, get battery voltage from WPILib */
        updateSimState(deltaTime, RobotController.getBatteryVoltage());
    }
    
}