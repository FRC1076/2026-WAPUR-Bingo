// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

package frc.robot.subsystems.drive;

import com.pathplanner.lib.config.PIDConstants;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;

public class DriveConstants {
    public static final int kOdometryUpdateFrequency = 100;

    // TODO: measure on Bingo (center-to-center distance between module wheels)
    public static final double wheelBase = Units.inchesToMeters(27.5);
    public static final double trackWidth = Units.inchesToMeters(27.5);

    /** Module positions relative to robot center. Bingo only has swerve modules on the front left
     *  and rear right; the other two corners are dead wheels. Order must match DriveSubsystem: FL, RR */
    public static final Translation2d[] moduleTranslations = new Translation2d[] {
        new Translation2d(wheelBase / 2.0, trackWidth / 2.0),       // FrontLeft
        // new Translation2d(wheelBase / 2.0, -trackWidth / 2.0),  // FrontRight (dead wheel)
        // new Translation2d(-wheelBase / 2.0, trackWidth / 2.0),  // RearLeft (dead wheel)
        new Translation2d(-wheelBase / 2.0, -trackWidth / 2.0)      // RearRight
    };

    public static class DriverControlConstants {
        public static final double singleClutchTranslationFactor = 0.6;
        public static final double singleClutchRotationFactor = 0.6;

        public static final double doubleClutchTranslationFactor = 0.35;
        public static final double doubleClutchRotationFactor = 0.35;

        // Capped low for the first drives. Raise once it drives correctly (never above MaxModuleSpeed)
        public static final double maxTranslationSpeedMPS = Units.feetToMeters(5);
        public static final double maxRotationSpeedRadPerSec = 4;

        /** Caps the joystick translation magnitude at 1 so diagonals aren't faster */
        public static final boolean useSpeedScaling = true;
    }

    public static class PathPlannerConstants {
        public static class Control {
            public static final PIDConstants transPID = new PIDConstants(5, 0, 0);
            public static final PIDConstants rotPID = new PIDConstants(5, 0, 0);
        }
    }

    public static class GyroConstants {
        /** True if the NavX is mounted upside down (Bingo's is, because of the Brainpan mount).
         *  Upside down reverses the direction the NavX reports yaw. */
        public static final boolean kNavXUpsideDown = true;
    }

    public static class ModuleConstants {
        public static class Common {
            public static class Drive {
                public static final int CurrentLimit = 60;
                public static final double gearRatio = 6.75; // SDS L2
                public static final double VoltageCompensation = 12;
                public static final double MaxModuleSpeed = Units.feetToMeters(15.1); // From the SDS website
                public static final double WheelDiameter = Units.inchesToMeters(4);
                public static final double WheelRadius = WheelDiameter / 2.0;
                public static final boolean Inverted = false;
                public static final double PositionConversionFactor = WheelDiameter * Math.PI / gearRatio; // motor rotations -> meters
                public static final double VelocityConversionFactor = PositionConversionFactor / 60; // motor RPM -> meters per second

                public static final double kP = 0.035;
                public static final double kI = 0.0;
                public static final double kD = 0.0012;

                public static final double kS = 0.0;
                public static final double kV = 2.78;
                public static final double kA = 0.0;
            }

            public static class Turn {
                public static final int CurrentLimit = 40;
                public static final double VoltageCompensation = 12;
                public static final double gearRatio = 12.8; // SDS MK4
                public static final boolean Inverted = false;
                public static final double RelativePositionConversionFactor = 2 * Math.PI / gearRatio; // motor rotations -> radians
                public static final double AbsolutePositionConversionFactor = 2 * Math.PI; // CANcoder rotations -> radians
                public static final double VelocityConversionFactor = RelativePositionConversionFactor / 60; // motor RPM -> rad/s

                public static final double kP = 3;
                public static final double kI = 0.0;
                public static final double kD = 0.05;

                public static final double kS = 0.012009;
            }
        }

        /** CAN IDs and CANcoder offsets for each module. Offsets are copied from 2025-WAPUR; re-zero them on Bingo. */
        public static enum ModuleConfig {
            FrontLeft(1, 11, 21, 0.219482421875),
            // FrontRight(2, 12, 22, -0.426513671875), // Dead wheel on Bingo
            // RearLeft(4, 14, 24, 0.0927734375), // Dead wheel on Bingo
            RearRight(3, 13, 23, 0.056396484375);

            public final int DrivePort;
            public final int TurnPort;
            public final int EncoderPort;
            public final double EncoderOffsetRots;

            private ModuleConfig(int DrivePort, int TurnPort, int EncoderPort, double EncoderOffsetRots) {
                this.DrivePort = DrivePort;
                this.TurnPort = TurnPort;
                this.EncoderPort = EncoderPort;
                this.EncoderOffsetRots = EncoderOffsetRots;
            }
        }
    }

    public static class SimConstants {
        public static final double kDriveKP = 0.05;
        public static final double kDriveKD = 0;

        public static final double kTurnKP = 8;
        public static final double kTurnKD = 0;
    }
}
