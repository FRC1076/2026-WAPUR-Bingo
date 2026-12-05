package frc.robot.subsystems.grabber;

import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

public class GrabberConstants {

    // all constants are either made up or taken from reference and are subject to change

    // CAN ID
    public static final int kMotorCANID = 31; // TODO: set this to the correct CAN ID (can't be 0, and can't match a drive motor)

    public static final boolean kInverted = false; // TODO: check this. Intake volts should pull game pieces in

    public static final IdleMode kIdleMode = IdleMode.kBrake;

    // current limit
    public static final int kCurrentLimit = 40;

    public static final double kVoltageCompensation = 12;

    // Gear ratio (motor rotations per grabber rotation)
    public static final double kGearRatio = 9.0; // TODO: set this to the real gear ratio

    public static final double kPositionConversionFactor = 2 * Math.PI / kGearRatio; // motor rotations -> grabber radians
    public static final double kVelocityConversionFactor = kPositionConversionFactor / 60; // motor RPM -> grabber rad/s

    // Applied voltage above this counts as "the motor is running" for the voltageApplied trigger
    public static final double kVoltageAppliedThreshold = 0.1;

    // Preset voltages
    public static final double kIntakeVolts = 6; // TODO: tune this value
    public static final double kOuttakeVolts = -6; // TODO: tune this value

    /** Gains for velocity control (Spark MAX slot 0), in volts per rad/s */
    public static class VelocityControl {
        public static final double kP = 0.0; // TODO: tune these values
        public static final double kI = 0.0;
        public static final double kD = 0.0;
        public static final double kS = 0.0;
        public static final double kV = 0.0;
        public static final double kA = 0.0;
    }

    /** Gains for position control (Spark MAX slot 1), in volts per radian */
    public static class PositionControl {
        public static final double kP = 0.0; // TODO: tune these values
        public static final double kI = 0.0;
        public static final double kD = 0.0;
        public static final double kS = 0.0;
    }
}
