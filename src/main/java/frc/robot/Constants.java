// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.CANBus;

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

        public static final double kControllerDeadband = 0.15; // stick values smaller than this are treated as 0
        public static final double kControllerTriggerThreshold = 0.7; // how far a trigger must be pressed to count as a button press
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
            REAL,
            SIM,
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
        // Everything on Bingo is on the roboRIO CAN bus (no CANivore)
        public static final CANBus kRioBus = CANBus.roboRIO();

        public static final int kPdhCanId = 1;
    }
}
