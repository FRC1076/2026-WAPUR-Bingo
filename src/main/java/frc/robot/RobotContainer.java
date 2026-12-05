// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.Constants.OIConstants;
import frc.robot.Constants.SystemConstants;
import frc.robot.Constants.SystemConstants.RobotMode;
import frc.robot.commands.drive.TeleopDriveCommand;
import frc.robot.subsystems.Elastic;
import frc.robot.subsystems.yoinker.YoinkerConstants;
import frc.robot.subsystems.yoinker.YoinkerIODisabled;
import frc.robot.subsystems.yoinker.YoinkerIOSim;
import frc.robot.subsystems.yoinker.YoinkerIOSparkMax;
import frc.robot.subsystems.yoinker.YoinkerSubsystem;
import frc.robot.subsystems.drive.DriveSubsystem;
import frc.robot.subsystems.drive.GyroIODisabled;
import frc.robot.subsystems.drive.GyroIONavX;
import frc.robot.subsystems.drive.ModuleIODisabled;
import frc.robot.subsystems.drive.ModuleIOHardware;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.DriveConstants.ModuleConstants.ModuleConfig;
import frc.robot.subsystems.grabber.GrabberConstants;
import frc.robot.subsystems.grabber.GrabberIODisabled;
import frc.robot.subsystems.grabber.GrabberIOSparkMax;
import frc.robot.subsystems.grabber.GrabberSubsystem;
import lib.hardware.hid.SamuraiXboxController;

import com.pathplanner.lib.auto.NamedCommands;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.RobotBase;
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
    // The robot's subsystems and commands are defined here...
    private final DriveSubsystem m_drive;
    private final GrabberSubsystem m_grabber;
    private final YoinkerSubsystem m_yoinker;

    private final Elastic m_elastic;

    // Command for the driver
    private final TeleopDriveCommand teleopDriveCommand;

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
        m_elastic = new Elastic();

        if (SystemConstants.kMode == RobotMode.REAL && RobotBase.isReal()) {
            // The robot is real! Use the real IO layers
            m_drive = new DriveSubsystem(
                new GyroIONavX(),
                new ModuleIOHardware(ModuleConfig.FrontLeft),
                // new ModuleIOHardware(ModuleConfig.FrontRight), // Dead wheel
                // new ModuleIOHardware(ModuleConfig.RearLeft), // Dead wheel
                new ModuleIOHardware(ModuleConfig.RearRight),
                m_elastic
            );
            m_grabber = new GrabberSubsystem(new GrabberIOSparkMax());
            // Yoinker is disabled for now. Swap back to YoinkerIOSparkMax to turn it on
            // m_yoinker = new YoinkerSubsystem(new YoinkerIOSparkMax());
            m_yoinker = new YoinkerSubsystem(new YoinkerIODisabled());
        } else if (SystemConstants.kMode == RobotMode.REPLAY) {
            // Replaying a log. The IO layers don't do anything, the log provides the inputs
            m_drive = new DriveSubsystem(
                new GyroIODisabled(),
                new ModuleIODisabled(),
                new ModuleIODisabled(),
                m_elastic
            );
            m_grabber = new GrabberSubsystem(new GrabberIODisabled());
            m_yoinker = new YoinkerSubsystem(new YoinkerIODisabled());
        } else {
            // The robot is not real. Use the disabled or simulation IO layers
            m_drive = new DriveSubsystem(
                new GyroIODisabled(),
                new ModuleIOSim(),
                new ModuleIOSim(),
                m_elastic
            );
            m_grabber = new GrabberSubsystem(new GrabberIODisabled());
            m_yoinker = new YoinkerSubsystem(new YoinkerIOSim());
        }

        registerNamedCommands();
        m_drive.configureAutoBuilder();

        // Simple non-PathPlanner auto
        m_elastic.addAutoOption("Drive Forward 2s",
            m_drive.CommandBuilder.driveForTime(new ChassisSpeeds(1.0, 0.0, 0.0), 2.0));

        // Joystick up is negative Y, so negate everything:
        // left stick forward -> +X (forward), left stick left -> +Y (left), right stick left -> +omega (counterclockwise)
        teleopDriveCommand = m_drive.CommandBuilder.teleopDrive(
            () -> -m_driverController.getLeftY(),
            () -> -m_driverController.getLeftX(),
            () -> -m_driverController.getRightX()
        );

        // Set the alliance color
        setAlliance(m_elastic.getSelectedTeamColor());

        // Configure the trigger bindings
        configureBindings();

        configureDriverBindings();

        configureOperatorBindings();

        configureTestBindings();
    }

    /** Use this method to define bindings that are not tied to a specific controller */
    private void configureBindings() {
        // Update alliance from Elastic
        new Trigger(() -> m_elastic.getSelectedTeamColor() == Alliance.Blue)
            .onTrue(Commands.runOnce(() -> setAlliance(Alliance.Blue)).ignoringDisable(true));
        new Trigger(() -> m_elastic.getSelectedTeamColor() == Alliance.Red)
            .onTrue(Commands.runOnce(() -> setAlliance(Alliance.Red)).ignoringDisable(true));
    }

    /** Bind triggers on driver controller to commands */
    private void configureDriverBindings() {
        m_drive.setDefaultCommand(teleopDriveCommand);

        // Reset gyro: Start. Face the robot away from the driver first!
        m_driverController.start()
            .onTrue(Commands.runOnce(() -> m_drive.resetHeading()).ignoringDisable(true));

        // Single clutch (slow mode): LB (held)
        m_driverController.leftBumper()
            .whileTrue(teleopDriveCommand.applySingleClutch());

        // Double clutch (slower mode): RB (held)
        m_driverController.rightBumper()
            .whileTrue(teleopDriveCommand.applyDoubleClutch());

        // Brake: left or right stick pressed in (held)
        m_driverController.leftStick().or(m_driverController.rightStick())
            .whileTrue(teleopDriveCommand.applySwerveBrake());

        // Grabber intake: LT (held)
        m_driverController.leftTrigger()
            .whileTrue(m_grabber.intake());

        // Grabber outtake: RT (held)
        m_driverController.rightTrigger()
            .whileTrue(m_grabber.outtake());
    }

    /** Bind triggers on operator controller to commands. Not used in test mode (see configureTestBindings) */
    private void configureOperatorBindings() {
        Trigger notTest = new Trigger(DriverStation::isTest).negate();

        // Run grabber in
        notTest.and(m_operatorController.a())
            .whileTrue(m_grabber.runVoltage(GrabberConstants.kIntakeVolts))
            .onFalse(m_grabber.stop());

        // Run grabber out
        notTest.and(m_operatorController.b())
            .whileTrue(m_grabber.runVoltage(GrabberConstants.kOuttakeVolts))
            .onFalse(m_grabber.stop());

        // Yoinker to stowed (0 degrees): X
        notTest.and(m_operatorController.x())
            .onTrue(m_yoinker.stow());

        // Yoinker straight up (90 degrees): Y
        notTest.and(m_operatorController.y())
            .onTrue(m_yoinker.raise());

        // Manual yoinker control: right stick up / down (stick up is negative Y). Holds position when released
        notTest.and(m_operatorController.rightActive())
            .whileTrue(m_yoinker.runVoltage(() -> -m_operatorController.getRightY() * YoinkerConstants.kMaxOperatorControlVolts))
            .onFalse(m_yoinker.holdPosition());

        // Re-zero the yoinker encoder: Back. Only press with the yoinker resting on its bottom stop!
        m_operatorController.back()
            .onTrue(m_yoinker.rezeroYoinker().ignoringDisable(true));
    }

    /**
     * Test-mode only bindings on the operator controller, for SysId characterization.
     * Run each routine once, in this order, then load the log into SysId.
     * A / B = quasistatic forward / reverse, X / Y = dynamic forward / reverse.
     * Hold LB to run the drivetrain's spin (turn motor) routines instead of the translation ones.
     * Hold RB to run the yoinker's routines. Start with the yoinker stowed; it stops itself at 0 and 90 degrees.
     * Releasing the button stops the routine.
     */
    private void configureTestBindings() {
        Trigger test = new Trigger(DriverStation::isTest);
        Trigger yoinker = m_operatorController.rightBumper();
        Trigger spin = m_operatorController.leftBumper().and(yoinker.negate());
        Trigger translation = spin.negate().and(yoinker.negate());
        var drive = m_drive.CommandBuilder;

        test.and(translation).and(m_operatorController.a()).whileTrue(drive.sysIdQuasistaticTranslation(Direction.kForward));
        test.and(translation).and(m_operatorController.b()).whileTrue(drive.sysIdQuasistaticTranslation(Direction.kReverse));
        test.and(translation).and(m_operatorController.x()).whileTrue(drive.sysIdDynamicTranslation(Direction.kForward));
        test.and(translation).and(m_operatorController.y()).whileTrue(drive.sysIdDynamicTranslation(Direction.kReverse));

        test.and(spin).and(m_operatorController.a()).whileTrue(drive.sysIdQuasistaticSpin(Direction.kForward));
        test.and(spin).and(m_operatorController.b()).whileTrue(drive.sysIdQuasistaticSpin(Direction.kReverse));
        test.and(spin).and(m_operatorController.x()).whileTrue(drive.sysIdDynamicSpin(Direction.kForward));
        test.and(spin).and(m_operatorController.y()).whileTrue(drive.sysIdDynamicSpin(Direction.kReverse));

        test.and(yoinker).and(m_operatorController.a()).whileTrue(m_yoinker.sysIdQuasistatic(Direction.kForward));
        test.and(yoinker).and(m_operatorController.b()).whileTrue(m_yoinker.sysIdQuasistatic(Direction.kReverse));
        test.and(yoinker).and(m_operatorController.x()).whileTrue(m_yoinker.sysIdDynamic(Direction.kForward));
        test.and(yoinker).and(m_operatorController.y()).whileTrue(m_yoinker.sysIdDynamic(Direction.kReverse));
    }

    /** Called from Robot.disabledInit. Stops every mechanism so nothing restarts on enable. */
    public void onDisable() {
        m_grabber.stopNow();
        m_yoinker.stopNow();
    }

    /** Called when the robot is enabled (auto, teleop or test) */
    public void onEnable() {
        m_grabber.stopNow();
        m_yoinker.holdCurrentPosition(); // Hold the yoinker where it is instead of jumping to an old target
    }

    /**
     * Use this to pass the autonomous command to the main {@link Robot} class.
     *
     * @return the command to run in autonomous
     */
    public Command getAutonomousCommand() {
        return m_elastic.getSelectedAutonomousCommand();
    }

    /** Commands that PathPlanner autos can use. Must be registered before the AutoBuilder is configured */
    public void registerNamedCommands() {
        NamedCommands.registerCommand("Intake", m_grabber.applyVoltage(GrabberConstants.kIntakeVolts));
        NamedCommands.registerCommand("Outtake", m_grabber.applyVoltage(GrabberConstants.kOuttakeVolts));
        NamedCommands.registerCommand("Stop Grabber", m_grabber.stop());
        NamedCommands.registerCommand("Yoinker Stow", m_yoinker.goToPosition(YoinkerConstants.kStowedAngleRadians));
        NamedCommands.registerCommand("Yoinker Up", m_yoinker.goToPosition(YoinkerConstants.kUpAngleRadians));
    }

    /** Command to raise thread priority */
    public static Command threadCommand() {
        return Commands.sequence(
            Commands.waitSeconds(25),
            Commands.runOnce(() -> Threads.setCurrentThreadPriority(true, 1)),
            Commands.print("Main Thread Priority raised to RT1 at " + Timer.getFPGATimestamp())
        ).ignoringDisable(true);
    }

    /** Command to change which alliance we are on */
    public void setAlliance(Alliance newAlliance) {
        m_drive.setAllianceRotation(newAlliance);
    }
}
