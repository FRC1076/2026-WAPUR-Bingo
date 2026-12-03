// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.CANBus;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation.Alliance;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */


public final class Constants {
    public static class OIConstants {
        public static final int kDriverControllerPort = 0;
        public static final int kOperatorControllerPort = 1;

        public static final double kControllerDeadband = 0.15;
        public static final double kControllerTriggerThreshold = 0.7;

        /** What the operator controller is bound to. Set to a SysId state to characterize the drivetrain. */
        public static final OperatorControllerStates kOperatorControllerState = OperatorControllerStates.NOTHING;

        public static enum OperatorControllerStates {
            NOTHING,
            DRIVETRAIN_SYSID_TRANS,
            DRIVETRAIN_SYSID_SPIN;
        }
    }

    public static class SystemConstants {
        public static final RobotMode kMode = RobotMode.REAL;
        public static final boolean kEnableSignalLogger = false;
        public static final boolean kEnableStatusLogger = false;
        public static final boolean kEnableRTPriority = true;
        public static final boolean kLogOdometry = true;
        public static final double kLoopPeriodMs = 20;
        public static final boolean kEnableSwitchablePDHChannel = true;
        public static final double kBrownoutVoltage = 6.75; // Rio default is 6.75V

        public static enum RobotMode {
            /** Real robot, all hardware enabled */
            REAL,
            /** Real robot with the drivetrain disabled (e.g. for testing on blocks without motors spinning) */
            REAL_NO_DRIVETRAIN,
            /** Physics simulation */
            SIM,
            /** Replay from an AdvantageKit log */
            REPLAY;
        }
    }

    /** Contains starting position and team */
    public static class GameConstants {
        public static Alliance teamColor = Alliance.Blue;
        public static AutonSides autonSide = AutonSides.Left;
        public static boolean rearRightCameraEnabledAuton = false; // Only set to true if running algae auton

        // Autonomous command is selected in getAutonomousCommand() in RobotContainer
        
        // States describing whether the auton is on the left or right side of the alliance
        public enum AutonSides {
            Left(false),
            Right(true);

            public final boolean isRightSide;

            private AutonSides (boolean isRightSide) {
                this.isRightSide = isRightSide;
            }
        }
    }

    public static class CANConstants {
        /** Everything on Bingo is on the roboRIO CAN bus (no CANivore) */
        public static final CANBus kRioBus = new CANBus("rio");

        public static final int kPdhCanId = 1;
    }

    public static class DriveConstants {
        // TODO: tune for Bingo
        public static final double maxTranslationSpeedMPS = Units.feetToMeters(5);
        public static final double maxRotationSpeedRadPerSec = 4;

        /** Caps the joystick translation magnitude at 1 so diagonals aren't faster */
        public static final boolean useSpeedScaling = true;

        public static final double singleClutchTranslationFactor = 0.6;
        public static final double singleClutchRotationFactor = 0.6;
        public static final double doubleClutchTranslationFactor = 0.35;
        public static final double doubleClutchRotationFactor = 0.35;

        public static final int odometryFrequencyHz = 100;

        // TODO: measure on Bingo (center-to-center distance between module wheels)
        public static final double wheelBase = Units.inchesToMeters(27.5);
        public static final double trackWidth = Units.inchesToMeters(27.5);

        /** Module positions relative to robot center. Bingo only has swerve modules on the front right
         *  and rear left; the other two corners are dead wheels. Order must match DriveSubsystem: FR, RL */
        public static final Translation2d[] moduleTranslations = new Translation2d[] {
            // new Translation2d(wheelBase / 2.0, trackWidth / 2.0),   // FrontLeft (dead wheel)
            new Translation2d(wheelBase / 2.0, -trackWidth / 2.0),      // FrontRight
            new Translation2d(-wheelBase / 2.0, trackWidth / 2.0),      // RearLeft
            // new Translation2d(-wheelBase / 2.0, -trackWidth / 2.0)  // RearRight (dead wheel)
        };

        public static class GyroConstants {
            /** True if the NavX is mounted upside down (Bingo's is, because of the Brainpan mount).
             *  Upside down reverses the direction the NavX reports yaw. */
            public static final boolean kNavXUpsideDown = true;
        }

        public static class PathPlannerConstants {
            public static final double kTranslationP = 5.0;
            public static final double kRotationP = 5.0;

            // Only used if deploy/pathplanner/settings.json can't be read
            public static final double kRobotMassKg = 50;
            public static final double kRobotMOI = 6;

            /** PathPlanner only supports 4-module robots, so give it all four corners of the frame.
             *  This only affects PathPlanner's path physics; the drivetrain itself uses the two real modules. */
            public static final Translation2d[] kFourCornerTranslations = new Translation2d[] {
                new Translation2d(wheelBase / 2.0, trackWidth / 2.0),
                new Translation2d(wheelBase / 2.0, -trackWidth / 2.0),
                new Translation2d(-wheelBase / 2.0, trackWidth / 2.0),
                new Translation2d(-wheelBase / 2.0, -trackWidth / 2.0)
            };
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
                    public static final double WheelCOF = 1.0;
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
                // FrontLeft(1, 11, 21, -0.026123046875), // Dead wheel on Bingo
                FrontRight(2, 12, 22, -0.426513671875),
                RearLeft(4, 14, 24, 0.0927734375);
                // RearRight(3, 13, 23, 0.0712890625); // Dead wheel on Bingo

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
}
