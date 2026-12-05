// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

// The contents of this file are based off those of
// team 6328 Mechanical Advantage's Spark Swerve Template

package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.drive.DriveConstants.moduleTranslations;
import static frc.robot.subsystems.drive.DriveConstants.ModuleConstants.Common.Drive.MaxModuleSpeed;

import frc.robot.PhysicalConstants.FieldConstants;
import frc.robot.commands.drive.TeleopDriveCommand;
import frc.robot.subsystems.Elastic;
import frc.robot.subsystems.drive.DriveConstants.PathPlannerConstants;

import java.util.function.DoubleSupplier;

import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathPlannerPath;

public class DriveSubsystem extends SubsystemBase {
    private final GyroIO gyroIO;
    private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();
    // Bingo only has two swerve modules (front right and rear left); the other corners are dead wheels
    private final Module[] modules = new Module[moduleTranslations.length]; // FR, RL
    private final Elastic elastic;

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

    /** Which way "forward" is for the driver: 0 degrees on blue, 180 degrees on red */
    private Rotation2d allianceRotation = Rotation2d.kZero;

    public final DriveCommandFactory CommandBuilder;

    public DriveSubsystem(
        GyroIO gyroIO,
        // ModuleIO FLModuleIO, // Dead wheel on Bingo
        ModuleIO FRModuleIO,
        ModuleIO RLModuleIO,
        // ModuleIO RRModuleIO  // Dead wheel on Bingo
        Elastic elastic
    ) {
        this.gyroIO = gyroIO;
        this.elastic = elastic;
        // modules[0] = new Module(FLModuleIO, "FrontLeft");
        modules[0] = new Module(FRModuleIO, "FrontRight");
        modules[1] = new Module(RLModuleIO, "RearLeft");
        // modules[3] = new Module(RRModuleIO, "RearRight");

        OdometryThread.getInstance().start();

        CommandBuilder = new DriveCommandFactory(this);
    }

    /**
     * Configures PathPlanner's AutoBuilder and builds the auto chooser.
     * Call after all named commands are registered.
     *
     * <p>PathPlanner only supports 4-module robots, so deploy/pathplanner/settings.json describes all four
     * corners. That's fine: PathPlanner outputs ChassisSpeeds, which driveCO converts to our 2 modules.
     */
    public void configureAutoBuilder() {
        try {
            AutoBuilder.configure(
                () -> elastic.getPathPlannerMirrored()
                    ? this.getMirroredPose()
                    : this.getPose(),
                (pose) -> {
                    if (elastic.getPathPlannerMirrored()) {
                        this.resetPoseMirrored(pose);
                    } else {
                        this.resetPose(pose);
                    }
                },
                () -> elastic.getPathPlannerMirrored()
                    ? mirrorSpeeds(this.getChassisSpeeds())
                    : this.getChassisSpeeds(),
                (speeds, feedforwards) -> {
                    if (elastic.getPathPlannerMirrored()) {
                        driveCOMirrored(speeds);
                    } else {
                        driveCO(speeds);
                    }
                },
                new PPHolonomicDriveController(
                    // PID constants for translation
                    PathPlannerConstants.Control.transPID,
                    // PID constants for rotation
                    PathPlannerConstants.Control.rotPID
                ),
                RobotConfig.fromGUISettings(),
                () -> elastic.getSelectedTeamColor() == Alliance.Red,
                this
            );

            elastic.buildAutoChooser();
        } catch (Exception ex) {
            DriverStation.reportError("Failed to load PathPlanner config and configure AutoBuilder", ex.getStackTrace());
        }
    }

    /* ######################################################################## */
    /* # Getters                                                              # */
    /* ######################################################################## */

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

    public Rotation2d getHeading() {
        return getPose().getRotation();
    }

    /** Returns the pose mirrored across the middle of the field (left side <-> right side) */
    public Pose2d getMirroredPose() {
        return mirrorPose(getPose());
    }

    /* ######################################################################## */
    /* # Pose and heading                                                     # */
    /* ######################################################################## */

    public void resetPose(Pose2d newPose) {
        for (Module module : modules) {
            module.resetTurnRelativeEncoder();
        }
        poseEstimator.resetPosition(rawGyroRotation, getModulePositions(), newPose);
    }

    /** Resets the pose from a pose on the mirrored side of the field */
    public void resetPoseMirrored(Pose2d mirroredPose) {
        resetPose(mirrorPose(mirroredPose));
    }

    /** Makes the direction the robot is facing "forward" (away from the driver). Face the robot away from you first! */
    public void resetHeading() {
        resetPose(new Pose2d(getPose().getTranslation(), allianceRotation));
    }

    /** Sets which way is "forward" for the driver, based on our alliance */
    public void setAllianceRotation(Alliance alliance) {
        if (alliance == Alliance.Red) {
            allianceRotation = Rotation2d.k180deg;
        } else {
            allianceRotation = Rotation2d.kZero;
        }
    }

    /* ######################################################################## */
    /* # Driving                                                              # */
    /* ######################################################################## */

    private void runModuleStates(SwerveModuleState[] setpointStates) {
        SwerveDriveKinematics.desaturateWheelSpeeds(setpointStates, MaxModuleSpeed);
        for (int i = 0; i < modules.length; i++) {
            modules[i].setDesiredState(setpointStates[i]);
        }
        Logger.recordOutput("SwerveStates/Setpoints", setpointStates);
        Logger.recordOutput("SwerveStates/Actual", getModuleStates());
    }

    /** Chassis-oriented driving */
    public void driveCO(ChassisSpeeds speeds) {
        runModuleStates(kinematics.toSwerveModuleStates(ChassisSpeeds.discretize(speeds, 0.02)));
    }

    /** Chassis-oriented driving, for paths on the mirrored side of the field */
    public void driveCOMirrored(ChassisSpeeds mirroredSpeeds) {
        driveCO(mirrorSpeeds(mirroredSpeeds));
    }

    /** Field-oriented driving from the driver's perspective (forward = away from our driver station) */
    public void driveFO(ChassisSpeeds speeds) {
        driveCO(ChassisSpeeds.fromFieldRelativeSpeeds(speeds, getHeading().minus(allianceRotation)));
    }

    /** Points the wheels toward the center of the robot so it's hard to push */
    public void brake() {
        SwerveModuleState[] states = new SwerveModuleState[modules.length];
        for (int i = 0; i < modules.length; i++) {
            states[i] = new SwerveModuleState(0, moduleTranslations[i].getAngle());
        }
        runModuleStates(states);
    }

    /** Stops all modules */
    public void stop() {
        driveCO(new ChassisSpeeds());
    }

    /* ######################################################################## */
    /* # Mirroring helpers (left side autos <-> right side autos)             # */
    /* ######################################################################## */

    private static Pose2d mirrorPose(Pose2d pose) {
        return new Pose2d(pose.getX(), FieldConstants.fieldWidth - pose.getY(), pose.getRotation().unaryMinus());
    }

    private static ChassisSpeeds mirrorSpeeds(ChassisSpeeds speeds) {
        return new ChassisSpeeds(speeds.vxMetersPerSecond, -speeds.vyMetersPerSecond, -speeds.omegaRadiansPerSecond);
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

        elastic.updateField(getPose()); // Update the robot's pose on Elastic
    }

    /* ######################################################################## */
    /* # SysId                                                                # */
    /* ######################################################################## */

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
        public TeleopDriveCommand teleopDrive(DoubleSupplier xSupplier, DoubleSupplier ySupplier, DoubleSupplier omegaSupplier) {
            return new TeleopDriveCommand(drive, xSupplier, ySupplier, omegaSupplier);
        }

        /** Follows a PathPlanner path */
        public Command followPath(PathPlannerPath path) {
            return AutoBuilder.followPath(path);
        }

        /** Drives robot-relative at a fixed speed for a set time, then stops. Useful as a simple auton */
        public Command driveForTime(ChassisSpeeds robotRelativeSpeeds, double seconds) {
            return Commands.run(() -> drive.driveCO(robotRelativeSpeeds), drive)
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
