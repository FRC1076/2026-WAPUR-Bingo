// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.Constants.CANConstants;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.GameConstants;
import frc.robot.Constants.OIConstants;
import frc.robot.Constants.SystemConstants;
import frc.robot.Constants.DriveConstants.ModuleConstants.ModuleConfig;
import frc.robot.Constants.SystemConstants.RobotMode;
import frc.robot.commands.drive.TeleopDriveCommand;
import frc.robot.subsystems.Elastic;
import frc.robot.subsystems.drive.DriveSubsystem;
import frc.robot.subsystems.drive.GyroIODisabled;
import frc.robot.subsystems.drive.GyroIONavX;
import frc.robot.subsystems.drive.ModuleIODisabled;
import frc.robot.subsystems.drive.ModuleIOHardware;
import frc.robot.subsystems.drive.ModuleIOSim;
import lib.hardware.hid.SamuraiXboxController;

import com.ctre.phoenix6.CANBus.CANBusStatus;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Threads;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
    // Subsystems
    private final DriveSubsystem m_drive;

    private final Elastic m_elastic;

    // Drive command
    private final TeleopDriveCommand m_driveCommand;

    // Controllers
    private final SamuraiXboxController m_driverController =
        new SamuraiXboxController(OIConstants.kDriverControllerPort)
            .withDeadband(OIConstants.kControllerDeadband)
            .withTriggerThreshold(OIConstants.kControllerTriggerThreshold);
    private final SamuraiXboxController m_operatorController =
        new SamuraiXboxController(OIConstants.kOperatorControllerPort)
            .withDeadband(OIConstants.kControllerDeadband)
            .withTriggerThreshold(OIConstants.kControllerTriggerThreshold);

    /** The container for the robot. Contains subsystems, OI devices, and commands. */
    public RobotContainer() {
        switch (getEffectiveMode()) {
            case REAL:
                m_drive = new DriveSubsystem(
                    new GyroIONavX(),
                    new ModuleIOHardware(ModuleConfig.FrontLeft),
                    new ModuleIOHardware(ModuleConfig.FrontRight),
                    new ModuleIOHardware(ModuleConfig.RearLeft),
                    new ModuleIOHardware(ModuleConfig.RearRight)
                );
                break;
            case SIM:
                m_drive = new DriveSubsystem(
                    new GyroIODisabled(),
                    new ModuleIOSim(),
                    new ModuleIOSim(),
                    new ModuleIOSim(),
                    new ModuleIOSim()
                );
                break;
            case REAL_NO_DRIVETRAIN:
            case REPLAY:
            default:
                m_drive = new DriveSubsystem(
                    new GyroIODisabled(),
                    new ModuleIODisabled(),
                    new ModuleIODisabled(),
                    new ModuleIODisabled(),
                    new ModuleIODisabled()
                );
                break;
        }

        // Must be created after the DriveSubsystem configures PathPlanner's AutoBuilder
        m_elastic = new Elastic();
        m_elastic.buildAutoChooser();
        m_elastic.addAutoOption("Drive Forward 2s",
            m_drive.CommandBuilder.driveForTime(new ChassisSpeeds(1.0, 0.0, 0.0), 2.0));

        // Set the alliance color
        setAlliance(m_elastic.getSelectedTeamColor());

        // Default drive command. Joystick up is negative Y, so negate everything:
        // left stick forward -> +X (forward), left stick left -> +Y (left), right stick left -> +omega (CCW)
        m_driveCommand = m_drive.CommandBuilder.driveTeleop(
            () -> -m_driverController.getLeftY(),
            () -> -m_driverController.getLeftX(),
            () -> -m_driverController.getRightX(),
            DriveConstants.useSpeedScaling
        );
        m_drive.setDefaultCommand(m_driveCommand);

        configureBindings();
        configureDriverBindings();
        configureOperatorBindings();
    }

    /** In simulation, REAL mode falls back to SIM so the code runs on a laptop without hardware */
    private static RobotMode getEffectiveMode() {
        if (RobotBase.isSimulation() && SystemConstants.kMode != RobotMode.REPLAY) {
            return RobotMode.SIM;
        }
        return SystemConstants.kMode;
    }

    /** Bindings that aren't on a controller */
    private void configureBindings() {
        // Update alliance from Elastic
        new Trigger(() -> m_elastic.getSelectedTeamColor() == Alliance.Blue)
            .onTrue(Commands.runOnce(() -> setAlliance(Alliance.Blue)).ignoringDisable(true));
        new Trigger(() -> m_elastic.getSelectedTeamColor() == Alliance.Red)
            .onTrue(Commands.runOnce(() -> setAlliance(Alliance.Red)).ignoringDisable(true));
    }

    /** Bind triggers on driver controller to commands */
    private void configureDriverBindings() {
        // Re-zero gyro: face the robot away from the driver and press start
        m_driverController.start()
            .onTrue(Commands.runOnce(m_drive::rezeroGyro).ignoringDisable(true));

        // Clutches (slow mode)
        m_driverController.leftBumper()
            .whileTrue(m_driveCommand.applySingleClutch());
        m_driverController.rightBumper()
            .whileTrue(m_driveCommand.applyDoubleClutch());
    }

    /** Bind triggers on operator controller to commands */
    private void configureOperatorBindings() {
        switch (OIConstants.kOperatorControllerState) {
            case DRIVETRAIN_SYSID_TRANS:
                m_operatorController.a().whileTrue(m_drive.CommandBuilder.sysIdQuasistaticTranslation(Direction.kForward));
                m_operatorController.b().whileTrue(m_drive.CommandBuilder.sysIdQuasistaticTranslation(Direction.kReverse));
                m_operatorController.x().whileTrue(m_drive.CommandBuilder.sysIdDynamicTranslation(Direction.kForward));
                m_operatorController.y().whileTrue(m_drive.CommandBuilder.sysIdDynamicTranslation(Direction.kReverse));
                break;
            case DRIVETRAIN_SYSID_SPIN:
                m_operatorController.a().whileTrue(m_drive.CommandBuilder.sysIdQuasistaticSpin(Direction.kForward));
                m_operatorController.b().whileTrue(m_drive.CommandBuilder.sysIdQuasistaticSpin(Direction.kReverse));
                m_operatorController.x().whileTrue(m_drive.CommandBuilder.sysIdDynamicSpin(Direction.kForward));
                m_operatorController.y().whileTrue(m_drive.CommandBuilder.sysIdDynamicSpin(Direction.kReverse));
                break;
            case NOTHING:
            default:
                break;
        }
    }

    /**
     * Use this to pass the autonomous command to the main {@link Robot} class.
     *
     * @return the command to run in autonomous
     */
    public Command getAutonomousCommand() {
        return m_elastic.getSelectedAutonomousCommand();
    }

    /** Called every loop from Robot.robotPeriodic() */
    public void periodic() {
        m_elastic.updateField(m_drive.getPose());
    }

    public CANBusStatus getCANivoreBusStatus() {
        return CANConstants.kCANivoreBus.getStatus();
    }

    /** Command to raise thread priority */
    public static Command threadCommand() {
        return Commands.sequence(
            Commands.waitSeconds(25),
            Commands.runOnce(() -> Threads.setCurrentThreadPriority(true, 1)),
            Commands.print("Main Thread Priority raised to RT1 at " + Timer.getFPGATimestamp())
        ).ignoringDisable(true);
    }

    /** Change which alliance we are on (used by PathPlanner to flip paths) */
    public void setAlliance(Alliance newAlliance) {
        GameConstants.teamColor = newAlliance;
    }
}
