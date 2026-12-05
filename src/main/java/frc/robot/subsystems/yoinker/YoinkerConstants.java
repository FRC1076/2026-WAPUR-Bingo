// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

package frc.robot.subsystems.yoinker;

import edu.wpi.first.math.util.Units;

/**
 * Angles are measured from horizontal: 0 = yoinker level (stowed), pi/2 = yoinker straight up.
 * The kCos gravity feedforward depends on 0 being horizontal, so keep it that way.
 */
public class YoinkerConstants {
    // CAN Id
    public static final int kCANId = 32; // TODO: set this to the correct CAN ID (can't match the grabber or a drive motor)

    // Voltage and current limits
    public static final int kSmartCurrentLimit = 40;
    public static final double kVoltageCompensation = 12;
    public static final double kMaxOperatorControlVolts = 3;

    // Inverted
    public static final boolean kMotorInverted = false; // TODO: check this. Positive volts should raise the yoinker

    // Software stops and PID tolerance
    public static final double kMinYoinkerAngleRadians = 0;
    public static final double kMaxYoinkerAngleRadians = Units.degreesToRadians(90);
    public static final double kYoinkerAngleToleranceRadians = Units.degreesToRadians(2);

    /** Also have the Spark MAX enforce the min and max angles (only correct if the encoder is zeroed correctly!) */
    public static final boolean kEnableSparkSoftLimits = true;

    // Preset angles
    public static final double kStowedAngleRadians = kMinYoinkerAngleRadians;
    public static final double kUpAngleRadians = kMaxYoinkerAngleRadians;

    /** The angle the yoinker is at when the robot turns on. The encoder is set to this on boot */
    public static final double kStartingAngleRadians = kStowedAngleRadians;

    // Relative encoder stuff
    public static final double kGearRatio = 87.5; // motor rotations per yoinker rotation
    public static final double kPositionConversionFactor = (2 * Math.PI) / kGearRatio; // motor rotations -> yoinker radians
    public static final double kVelocityConversionFactor = kPositionConversionFactor / 60; // motor RPM -> yoinker rad/s

    // PID (volts per radian of error). TODO: tune these values
    public static final double kP = 8;
    public static final double kI = 0;
    public static final double kD = 0;

    // Feedforward. TODO: tune these values (SysId can find them)
    public static final double kS = 0;
    public static final double kCos = 0.3; // volts needed to hold the yoinker level against gravity
    public static final double kV = 0;
    public static final double kA = 0;

    /** Converts yoinker radians to yoinker rotations, for the kCos gravity feedforward */
    public static final double kCosRatio = 1.0 / (2.0 * Math.PI);

    // MAXMotion profile, in yoinker rad/s and rad/s/s
    public static final double kCruiseVelocity = Math.PI;
    public static final double kMaxAccel = 2 * Math.PI;
    public static final double kAllowedProfileError = Units.degreesToRadians(5);

    /** Physical properties, only used for simulation */
    public static class YoinkerSimConstants {
        public static final double kYoinkerLengthMeters = Units.inchesToMeters(20);
        public static final double kYoinkerMassKg = Units.lbsToKilograms(4);

        public static final double kP = 20;
        public static final double kI = 0;
        public static final double kD = 0;
        public static final double kG = 0.5; // volts to hold the simulated yoinker level
    }
}
