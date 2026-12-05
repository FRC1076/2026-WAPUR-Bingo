// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

// The contents of this file are based off those of
// team 6328 Mechanical Advantage's Spark Swerve Template

package frc.robot.subsystems.drive;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.robot.subsystems.drive.DriveConstants.ModuleConstants.Common.Drive;
import frc.robot.subsystems.drive.DriveConstants.ModuleConstants.Common.Turn;

public class Module {
    private final ModuleIO io;
    private final String ID;
    private final ModuleIOInputsAutoLogged inputs = new ModuleIOInputsAutoLogged();
    private final SimpleMotorFeedforward driveFF = new SimpleMotorFeedforward(Drive.kS, Drive.kV, Drive.kA, 0.02);
    private SwerveModulePosition[] odometryModulePositions = new SwerveModulePosition[] {};
    private double[] odometryTimestamps = new double[] {};

    public Module(ModuleIO io, String ID) {
        this.io = io;
        this.ID = ID;
    }

    public void resetTurnRelativeEncoder() {
        io.resetTurnRelativeEncoder();
    }

    /** Sets desired state in closed-loop mode */
    public void setDesiredState(SwerveModuleState state) {
        Rotation2d currentAngle = Rotation2d.fromRadians(inputs.turnPosition);
        state.optimize(currentAngle);
        state.cosineScale(currentAngle);
        io.setDriveVelocity(state.speedMetersPerSecond, driveFF.calculate(state.speedMetersPerSecond));
        io.setTurnPosition(state.angle.getRadians(), Turn.kS);
    }

    /** Runs module with specified drive voltage while holding the wheel at zero degrees */
    public void runTranslationCharacterization(double volts) {
        io.setDriveVolts(volts);
        io.setTurnPosition(0, Turn.kS);
    }

    /** Runs the turn motor with the specified voltage and no drive output */
    public void runSpinCharacterization(double volts) {
        io.setDriveVolts(0);
        io.setTurnVolts(volts);
    }

    public void stop() {
        io.setDriveVolts(0.0);
        io.setTurnVolts(0.0);
    }

    public double[] getOdometryTimestamps() {
        return odometryTimestamps;
    }

    public SwerveModulePosition getPosition() {
        return new SwerveModulePosition(inputs.drivePositionMeters, Rotation2d.fromRadians(inputs.turnPosition));
    }

    public SwerveModuleState getState() {
        return new SwerveModuleState(inputs.driveVelocityMetersPerSec, Rotation2d.fromRadians(inputs.turnPosition));
    }

    public SwerveModulePosition[] getOdometryModulePositions() {
        return odometryModulePositions;
    }

    /** Must be called by DriveSubsystem from the main thread, after OdometryThread.poll() */
    public void periodic() {
        io.periodic();
        io.updateInputs(inputs);
        Logger.processInputs("Drive/" + ID, inputs);

        // Use the logged arrays (not the live thread count) so this also works in replay
        int sampleCount = Math.min(inputs.odometryTimestamps.length,
            Math.min(inputs.odometryDrivePositionsMeters.length, inputs.odometryTurnPositions.length));
        odometryModulePositions = new SwerveModulePosition[sampleCount];
        odometryTimestamps = new double[sampleCount];
        for (int i = 0; i < sampleCount; i++) {
            odometryModulePositions[i] = new SwerveModulePosition(inputs.odometryDrivePositionsMeters[i], inputs.odometryTurnPositions[i]);
            odometryTimestamps[i] = inputs.odometryTimestamps[i];
        }
    }
}
