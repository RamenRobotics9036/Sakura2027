package frc.robot.general.bot_configurations;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;

import frc.robot.subsystems.swerve.SwerveIOWaffle;
import frc.robot.subsystems.swerve.SwerveSubsystem;
import frc.robot.subsystems.swerve.constants.SwerveWaffleConstants;

public class BotConfigWaffle implements BotConfigInterface {
    /** 
     * CAN bus that the devices are located on;
     * All swerve devices must share the same CAN bus
     */
    public static final CANBus kCANBus = new CANBus("", "./logs/example.hoot");
    
    public CANBus getCanBus() {
        return kCANBus;
    }


    /** The CAN id of the Pigeon gyro. */
    private static final int kPigeonId = 7;

    /** Configs for the Pigeon 2; leave this null to skip applying Pigeon 2 configs */
    private static final Pigeon2Configuration pigeonConfigs = null;

    public int getPigeonId() {
        return kPigeonId;
    }

    public Pigeon2Configuration getPigeon2Configuration() {
        return pigeonConfigs;
    }

    
    // The TunerSwerveDrivetrain class expects us to give it
    // the configurations for the drivetrain and all motors.
    public static SwerveDrivetrainConstants kDrivetrainConstants = new SwerveDrivetrainConstants()
        .withCANBusName(kCANBus.getName())
        .withPigeon2Id(kPigeonId)
        .withPigeon2Configs(pigeonConfigs);

    public SwerveSubsystem createDrivetrain() {
        return new SwerveIOWaffle(kDrivetrainConstants);
    }


    /** Top driving speed: the speed the Waffle reaches at 12 volts. */
    static final double kMaxSpeed = SwerveWaffleConstants.kSpeedAt12Volts.in(MetersPerSecond);

    /** Top rotation speed: 3/4 of a rotation per second. */
    static final double kMaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond);

    public double getMaxSpeed() {
        return kMaxSpeed;
    }

    public double getMaxAngularRate() {
        return kMaxAngularRate;
    }
}
