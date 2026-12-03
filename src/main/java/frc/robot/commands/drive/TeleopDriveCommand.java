// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

package frc.robot.commands.drive;

import static frc.robot.Constants.DriveConstants.doubleClutchRotationFactor;
import static frc.robot.Constants.DriveConstants.doubleClutchTranslationFactor;
import static frc.robot.Constants.DriveConstants.maxRotationSpeedRadPerSec;
import static frc.robot.Constants.DriveConstants.maxTranslationSpeedMPS;
import static frc.robot.Constants.DriveConstants.singleClutchRotationFactor;
import static frc.robot.Constants.DriveConstants.singleClutchTranslationFactor;

import java.util.function.Consumer;
import java.util.function.DoubleSupplier;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.drive.DriveSubsystem;

/** Joystick driving with squared inputs and optional clutches (based on 2025-WAPUR TeleopDriveCommandV2) */
public class TeleopDriveCommand extends Command {
    private final DoubleSupplier rawXSupplier;
    private final DoubleSupplier rawYSupplier;
    private final DoubleSupplier rawOmegaSupplier;

    private final Consumer<ChassisSpeeds> driveConsumer;

    private double transClutchFactor = 1;
    private double rotClutchFactor = 1;

    private final boolean useSpeedScaling;

    /**
     * @param xSupplier forward speed, -1 to 1 (positive = away from driver)
     * @param ySupplier left speed, -1 to 1 (positive = left)
     * @param omegaSupplier rotation speed, -1 to 1 (positive = counterclockwise)
     */
    public TeleopDriveCommand(
        DriveSubsystem drive,
        Consumer<ChassisSpeeds> driveConsumer,
        DoubleSupplier xSupplier,
        DoubleSupplier ySupplier,
        DoubleSupplier omegaSupplier,
        boolean useSpeedScaling
    ) {
        this.driveConsumer = driveConsumer;
        this.rawXSupplier = xSupplier;
        this.rawYSupplier = ySupplier;
        this.rawOmegaSupplier = omegaSupplier;
        this.useSpeedScaling = useSpeedScaling;

        addRequirements(drive);
    }

    private Translation2d getLinearVelocityFromJoysticks(double x, double y) {
        double linearMagnitude = Math.hypot(x, y);
        Rotation2d linearDirection = new Rotation2d(x, y);

        // Square magnitude for finer control at low speeds
        linearMagnitude = linearMagnitude * linearMagnitude;

        if (useSpeedScaling) {
            // Cap at 1 instead of sqrt(2) so diagonals aren't faster
            linearMagnitude = Math.min(linearMagnitude, 1);
        }

        linearMagnitude *= transClutchFactor * maxTranslationSpeedMPS;

        return new Translation2d(linearMagnitude, linearDirection);
    }

    @Override
    public void execute() {
        double x = rawXSupplier.getAsDouble();
        double y = rawYSupplier.getAsDouble();
        Translation2d linearVelocity = (x == 0 && y == 0) ? Translation2d.kZero : getLinearVelocityFromJoysticks(x, y);

        double omegaRaw = rawOmegaSupplier.getAsDouble();
        double omega = Math.copySign(omegaRaw * omegaRaw, omegaRaw) * rotClutchFactor * maxRotationSpeedRadPerSec;

        driveConsumer.accept(new ChassisSpeeds(linearVelocity.getX(), linearVelocity.getY(), omega));
    }

    // Automatically ends when teleop is not enabled
    @Override
    public boolean isFinished() {
        return !DriverStation.isTeleopEnabled();
    }

    public void setClutchFactors(double transFactor, double rotFactor) {
        this.transClutchFactor = transFactor;
        this.rotClutchFactor = rotFactor;
    }

    /** Returns a command that applies a clutch while it runs */
    public Command applyClutchFactors(double transFactor, double rotFactor) {
        return Commands.startEnd(
            () -> setClutchFactors(transFactor, rotFactor),
            () -> setClutchFactors(1.0, 1.0));
    }

    public Command applySingleClutch() {
        return applyClutchFactors(singleClutchTranslationFactor, singleClutchRotationFactor);
    }

    public Command applyDoubleClutch() {
        return applyClutchFactors(doubleClutchTranslationFactor, doubleClutchRotationFactor);
    }
}
