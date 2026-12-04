package frc.robot.subsystems.grabber;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import frc.robot.Constants.CANConstants;

public class GrabberConstants {

    public static final int kID = 0; // NEED TO ADD
    public static final CANBus kCanBus = CANConstants.kRioBus; // TODO: check

    public static final boolean kInverted = false; // TODO check this

    public static final double kGearRatio = 1; // TODO: set this to the real gear ratio

    public static final double kVelocityFilterTimeConstant = 0.0;

    // Preset voltages
    public static final double kIntakeVolts = 6;
    public static final double kOuttakeVolts = -6;

    public static final double kPeakForwardVoltage = 12; //TODO check this.
    public static final double kPeakReverseVoltage = -12;

    public static final NeutralModeValue kNeutralMode = NeutralModeValue.Brake;

    public static final boolean kUseFOC = true;

    // Applied voltage above this counts as "the motor is running" for the voltageApplied triggers
    public static final double kVoltageAppliedThreshold = 0.1;

    // Current limits
    public static final int kCurrentLimit = 40;

    public static final boolean kMotorInverted = true; // SWITCH?

    // Gear ratio
    public static final double kMotorToRotationsRatio = 9.0;

    public static final double kPositionFactor = 2 * Math.PI / kMotorToRotationsRatio;
    public static final double kVelocityFactor = kPositionFactor / 60;
    public static final double kMaxAcceleration = 1000000; // FIND
    public static final double kAllowedProfileError = 0.05;
    public static final NeutralMode kNeutralModeTalonSRX = NeutralMode.Brake;
    public static final IdleMode kIdleModeSparkMax = IdleMode.kBrake;


    // Closed-loop (TUNE ALL)
    public static final int kPIDSlot = 0;
    public static final double kP = 1; 
    public static final double kI = 0;
    public static final double kD = 0;
    public static final double kS = 0;
    public static final double kV = 0; 
    public static final double kA = 0;
    
}
    
}
