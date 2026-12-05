// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

package frc.robot.commands.drive;

import frc.robot.subsystems.drive.DriveSubsystem;

import static frc.robot.subsystems.drive.DriveConstants.DriverControlConstants.doubleClutchRotationFactor;
import static frc.robot.subsystems.drive.DriveConstants.DriverControlConstants.doubleClutchTranslationFactor;
import static frc.robot.subsystems.drive.DriveConstants.DriverControlConstants.maxRotationSpeedRadPerSec;
import static frc.robot.subsystems.drive.DriveConstants.DriverControlConstants.maxTranslationSpeedMPS;
import static frc.robot.subsystems.drive.DriveConstants.DriverControlConstants.singleClutchRotationFactor;
import static frc.robot.subsystems.drive.DriveConstants.DriverControlConstants.singleClutchTranslationFactor;
import static frc.robot.subsystems.drive.DriveConstants.DriverControlConstants.useSpeedScaling;

import java.util.function.DoubleSupplier;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

public class TeleopDriveCommand extends Command {
    // The raw joystick suppliers (-1 to 1), unaffected by the clutches
    private final DoubleSupplier rawXSupplier;
    private final DoubleSupplier rawYSupplier;
    private final DoubleSupplier rawOmegaSupplier;

    // The required drive subsystem
    private final DriveSubsystem m_drive;

    // The clutch factors being used
    private double transClutch = 1.0;
    private double rotClutch = 1.0;

    // When true, the wheels point inward and the robot doesn't move
    private boolean braking = false;

    /**
     * @param xSupplier forward speed, -1 to 1 (positive = away from driver)
     * @param ySupplier left speed, -1 to 1 (positive = left)
     * @param omegaSupplier rotation speed, -1 to 1 (positive = counterclockwise)
     */
    public TeleopDriveCommand(DriveSubsystem drive, DoubleSupplier xSupplier, DoubleSupplier ySupplier, DoubleSupplier omegaSupplier) {
        m_drive = drive;
        rawXSupplier = xSupplier;
        rawYSupplier = ySupplier;
        rawOmegaSupplier = omegaSupplier;
        addRequirements(drive);
    }

    /* ######################################################################## */
    /* # Standard methods inherited from Command                              # */
    /* ######################################################################## */

    @Override
    public void execute() {
        if (braking) {
            m_drive.brake();
            return;
        }

        Translation2d linearVelocity = getLinearVelocityFromJoysticks(rawXSupplier.getAsDouble(), rawYSupplier.getAsDouble());

        // Square rotation for finer control at low speeds
        double omegaRaw = rawOmegaSupplier.getAsDouble();
        double omega = Math.copySign(omegaRaw * omegaRaw, omegaRaw) * rotClutch * maxRotationSpeedRadPerSec;

        m_drive.driveFO(new ChassisSpeeds(linearVelocity.getX(), linearVelocity.getY(), omega));
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    /* ######################################################################## */
    /* # Internal Utility Methods                                             # */
    /* ######################################################################## */

    /** Converts joystick values to a field-relative velocity in m/s, with squared inputs and clutches applied */
    private Translation2d getLinearVelocityFromJoysticks(double x, double y) {
        if (x == 0 && y == 0) {
            return Translation2d.kZero;
        }

        // Square magnitude for finer control at low speeds
        double linearMagnitude = Math.hypot(x, y);
        linearMagnitude = linearMagnitude * linearMagnitude;

        if (useSpeedScaling) {
            // Cap at 1 instead of sqrt(2) so diagonals aren't faster
            linearMagnitude = Math.min(linearMagnitude, 1);
        }

        linearMagnitude *= transClutch * maxTranslationSpeedMPS;

        return new Translation2d(linearMagnitude, new Rotation2d(x, y));
    }

    /** Sets an arbitrary clutch factor */
    private void setClutchFactor(double transClutch, double rotClutch) {
        this.transClutch = transClutch;
        this.rotClutch = rotClutch;
    }

    /* ######################################################################## */
    /* # Public Command Factories                                             # */
    /* ######################################################################## */

    /** Returns a command that applies an arbitrary clutch factor */
    public Command applyClutchFactor(double transClutch, double rotClutch) {
        return Commands.startEnd(
            () -> setClutchFactor(transClutch, rotClutch),
            () -> setClutchFactor(1.0, 1.0)
        );
    }

    /** Returns a command that applies a single clutch to the TeleopDriveCommand */
    public Command applySingleClutch() {
        return applyClutchFactor(singleClutchTranslationFactor, singleClutchRotationFactor);
    }

    /** Returns a command that applies a double clutch to the TeleopDriveCommand */
    public Command applyDoubleClutch() {
        return applyClutchFactor(doubleClutchTranslationFactor, doubleClutchRotationFactor);
    }

    /** Returns a command that points the wheels inward so the robot is hard to push */
    public Command applySwerveBrake() {
        return Commands.startEnd(
            () -> braking = true,
            () -> braking = false
        );
    }
}
