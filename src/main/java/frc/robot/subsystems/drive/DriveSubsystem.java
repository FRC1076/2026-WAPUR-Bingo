// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

// The contents of this file are based off those of
// team 6328 Mechanical Advantage's Spark Swerve Template

package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.Volts;
import static frc.robot.Constants.DriveConstants.moduleTranslations;
import static frc.robot.Constants.DriveConstants.ModuleConstants.Common.Drive.MaxModuleSpeed;

import java.util.function.DoubleSupplier;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;

import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.DriveConstants.ModuleConstants.Common.Drive;
import frc.robot.Constants.DriveConstants.PathPlannerConstants;
import frc.robot.Constants.GameConstants;
import frc.robot.commands.drive.TeleopDriveCommand;

public class DriveSubsystem extends SubsystemBase {
    private final GyroIO gyroIO;
    private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();
    // Bingo only has two swerve modules (front right and rear left); the other corners are dead wheels
    private final Module[] modules = new Module[moduleTranslations.length]; // FR, RL

    private final SwerveDriveKinematics kinematics = new SwerveDriveKinematics(moduleTranslations);
    private Rotation2d rawGyroRotation = new Rotation2d();
    private final SwerveModulePosition[] lastModulePositions = new SwerveModulePosition[] {
        // new SwerveModulePosition(), // FrontLeft (dead wheel)
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        // new SwerveModulePosition()  // RearRight (dead wheel)
    }; // For delta tracking

    private final SwerveDrivePoseEstimator poseEstimator =
        new SwerveDrivePoseEstimator(kinematics, rawGyroRotation, lastModulePositions, new Pose2d());

    public final DriveCommandFactory CommandBuilder;

    public DriveSubsystem(
        GyroIO gyroIO,
        // ModuleIO FLModuleIO, // Dead wheel on Bingo
        ModuleIO FRModuleIO,
        ModuleIO RLModuleIO
        // ModuleIO RRModuleIO  // Dead wheel on Bingo
    ) {
        this.gyroIO = gyroIO;
        // modules[0] = new Module(FLModuleIO, "FrontLeft");
        modules[0] = new Module(FRModuleIO, "FrontRight");
        modules[1] = new Module(RLModuleIO, "RearLeft");
        // modules[3] = new Module(RRModuleIO, "RearRight");

        OdometryThread.getInstance().start();

        CommandBuilder = new DriveCommandFactory(this);

        // Configure PathPlanner. PathPlanner only supports 4 modules, so its config describes all four
        // corners. That's fine: it outputs ChassisSpeeds, which driveCLCO converts to our 2 modules.
        RobotConfig config;
        try {
            config = RobotConfig.fromGUISettings();
        } catch (Exception e) {
            DriverStation.reportWarning("Could not load PathPlanner settings, using defaults: " + e.getMessage(), false);
            config = new RobotConfig(
                PathPlannerConstants.kRobotMassKg,
                PathPlannerConstants.kRobotMOI,
                new ModuleConfig(Drive.WheelRadius, MaxModuleSpeed, Drive.WheelCOF, DCMotor.getNEO(1).withReduction(Drive.gearRatio), Drive.CurrentLimit, 1),
                PathPlannerConstants.kFourCornerTranslations
            );
        }

        AutoBuilder.configure(
            this::getPose,
            this::resetPose,
            this::getChassisSpeeds,
            (speeds, feedforwards) -> driveCLCO(speeds),
            new PPHolonomicDriveController(
                new PIDConstants(PathPlannerConstants.kTranslationP, 0.0, 0.0),
                new PIDConstants(PathPlannerConstants.kRotationP, 0.0, 0.0)
            ),
            config,
            () -> GameConstants.teamColor == Alliance.Red,
            this
        );
    }

    public SwerveModuleState[] getModuleStates() {
        SwerveModuleState[] states = new SwerveModuleState[modules.length];
        for (int i = 0; i < modules.length; i++) {
            states[i] = modules[i].getState();
        }
        return states;
    }

    /** Returns the module positions (turn angles and drive positions) for all of the modules. */
    private SwerveModulePosition[] getModulePositions() {
        SwerveModulePosition[] positions = new SwerveModulePosition[modules.length];
        for (int i = 0; i < modules.length; i++) {
            positions[i] = modules[i].getPosition();
        }
        return positions;
    }

    /** Robot-relative chassis speeds */
    public ChassisSpeeds getChassisSpeeds() {
        return kinematics.toChassisSpeeds(getModuleStates());
    }

    @AutoLogOutput(key = "Odometry/Robot")
    public Pose2d getPose() {
        return poseEstimator.getEstimatedPosition();
    }

    public void resetPose(Pose2d newPose) {
        for (Module module : modules) {
            module.resetTurnRelativeEncoder();
        }
        poseEstimator.resetPosition(rawGyroRotation, getModulePositions(), newPose);
    }

    private void runModuleStates(SwerveModuleState[] setpointStates) {
        SwerveDriveKinematics.desaturateWheelSpeeds(setpointStates, MaxModuleSpeed);
        for (int i = 0; i < modules.length; i++) {
            modules[i].setDesiredState(setpointStates[i]);
        }
        Logger.recordOutput("SwerveStates/Setpoints", setpointStates);
        Logger.recordOutput("SwerveStates/Actual", getModuleStates());
    }

    /** Chassis-oriented closed-loop driving */
    public void driveCLCO(ChassisSpeeds speeds) {
        runModuleStates(kinematics.toSwerveModuleStates(ChassisSpeeds.discretize(speeds, 0.02)));
    }

    /** Field-oriented closed-loop driving, relative to the heading the gyro was last zeroed at */
    public void driveCLFO(ChassisSpeeds speeds) {
        driveCLCO(ChassisSpeeds.fromFieldRelativeSpeeds(speeds, rawGyroRotation));
    }

    /** Stops all modules */
    public void stop() {
        driveCLCO(new ChassisSpeeds());
    }

    /** Reset the current heading of the gyro to zero (the direction the robot is facing becomes "forward") */
    public void rezeroGyro() {
        gyroIO.reset();
        rawGyroRotation = new Rotation2d();
    }

    @Override
    public void periodic() {
        // MUST BE CALLED BEFORE CONSUMING DATA FROM THE ODOMETRY THREAD
        OdometryThread.getInstance().poll();

        gyroIO.updateInputs(gyroInputs);
        Logger.processInputs("Drive/Gyro", gyroInputs);

        for (Module module : modules) {
            module.periodic();
        }

        if (DriverStation.isDisabled()) {
            for (Module module : modules) {
                module.stop();
            }
            Logger.recordOutput("SwerveStates/Setpoints", new SwerveModuleState[] {});
        }

        // Update odometry with every high-frequency sample
        int sampleCount = modules[0].getOdometryTimestamps().length;
        for (Module module : modules) {
            sampleCount = Math.min(sampleCount, module.getOdometryModulePositions().length);
        }
        boolean useGyro = gyroInputs.connected && gyroInputs.odometryYawPositions.length >= sampleCount;
        double[] sampleTimestamps = modules[0].getOdometryTimestamps();
        for (int i = 0; i < sampleCount; i++) {
            SwerveModulePosition[] modulePositions = new SwerveModulePosition[modules.length];
            SwerveModulePosition[] moduleDeltas = new SwerveModulePosition[modules.length];
            for (int modIndex = 0; modIndex < modules.length; modIndex++) {
                modulePositions[modIndex] = modules[modIndex].getOdometryModulePositions()[i];
                moduleDeltas[modIndex] = new SwerveModulePosition(
                    modulePositions[modIndex].distanceMeters - lastModulePositions[modIndex].distanceMeters,
                    modulePositions[modIndex].angle);
                lastModulePositions[modIndex] = modulePositions[modIndex];
            }
            if (useGyro) {
                rawGyroRotation = gyroInputs.odometryYawPositions[i];
            } else {
                // No gyro: estimate rotation from module deltas
                Twist2d twist = kinematics.toTwist2d(moduleDeltas);
                rawGyroRotation = rawGyroRotation.plus(Rotation2d.fromRadians(twist.dtheta));
            }
            poseEstimator.updateWithTime(sampleTimestamps[i], rawGyroRotation, modulePositions);
        }

        if (gyroInputs.connected) {
            rawGyroRotation = gyroInputs.yawPosition;
        }
    }

    /* SYSID */
    private void runTranslationCharacterization(double volts) {
        for (Module module : modules) {
            module.runTranslationCharacterization(volts);
        }
    }

    private void runSpinCharacterization(double volts) {
        for (Module module : modules) {
            module.runSpinCharacterization(volts);
        }
    }

    /** Translation SysId (drive motors, wheels held straight) */
    private final SysIdRoutine m_sysIdRoutineTranslation = new SysIdRoutine(
        new SysIdRoutine.Config(
            null,
            Volts.of(4),
            null,
            state -> Logger.recordOutput("Drive/SysIdStateTranslation", state.toString())),
        new SysIdRoutine.Mechanism(output -> runTranslationCharacterization(output.in(Volts)), null, this));

    /** Spin SysId (turn motors only) */
    private final SysIdRoutine m_sysIdRoutineSpin = new SysIdRoutine(
        new SysIdRoutine.Config(
            null,
            Volts.of(4),
            null,
            state -> Logger.recordOutput("Drive/SysIdStateSpin", state.toString())),
        new SysIdRoutine.Mechanism(output -> runSpinCharacterization(output.in(Volts)), null, this));

    public DriveCommandFactory getCommandBuilder() {
        return CommandBuilder;
    }

    /** Builds the drive commands */
    public class DriveCommandFactory {
        private final DriveSubsystem drive;

        private DriveCommandFactory(DriveSubsystem drive) {
            this.drive = drive;
        }

        /** Field-oriented teleop driving */
        public TeleopDriveCommand driveTeleop(DoubleSupplier xSupplier, DoubleSupplier ySupplier, DoubleSupplier omegaSupplier, boolean useSpeedScaling) {
            return new TeleopDriveCommand(drive, drive::driveCLFO, xSupplier, ySupplier, omegaSupplier, useSpeedScaling);
        }

        /** Drives robot-relative at a fixed speed for a set time, then stops. Useful as a simple auton */
        public Command driveForTime(ChassisSpeeds robotRelativeSpeeds, double seconds) {
            return Commands.run(() -> drive.driveCLCO(robotRelativeSpeeds), drive)
                .withTimeout(seconds)
                .finallyDo(drive::stop);
        }

        public Command sysIdQuasistaticTranslation(SysIdRoutine.Direction direction) {
            return m_sysIdRoutineTranslation.quasistatic(direction);
        }

        public Command sysIdDynamicTranslation(SysIdRoutine.Direction direction) {
            return m_sysIdRoutineTranslation.dynamic(direction);
        }

        public Command sysIdQuasistaticSpin(SysIdRoutine.Direction direction) {
            return m_sysIdRoutineSpin.quasistatic(direction);
        }

        public Command sysIdDynamicSpin(SysIdRoutine.Direction direction) {
            return m_sysIdRoutineSpin.dynamic(direction);
        }
    }
}
