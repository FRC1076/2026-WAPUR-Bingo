// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

package frc.robot.subsystems.arm;

import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Volts;

import java.util.function.DoubleSupplier;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

public class ArmSubsystem extends SubsystemBase {
    private final ArmIO io;
    private final ArmIOInputsAutoLogged inputs = new ArmIOInputsAutoLogged();
    private final SysIdRoutine sysId;

    private boolean applySoftwareStop = false;

    /** The angle the arm PID is trying to reach. NaN when the arm is in voltage control */
    private double targetAngleRadians = Double.NaN;

    /** True when the arm PID has a target and the arm is within tolerance of it */
    public final Trigger atSetpoint = new Trigger(this::isAtSetpoint);

    public ArmSubsystem(ArmIO io) {
        this.io = io;

        sysId = new SysIdRoutine(
            new SysIdRoutine.Config(
                Volts.per(Second).of(0.5), Volts.of(2), null,
                (state) -> Logger.recordOutput("Arm/SysIDState", state.toString())
            ),
            new SysIdRoutine.Mechanism(
                (voltage) -> setVoltage(voltage.in(Volts), false),
                (log) ->
                    log.motor("Arm Neo")
                    .voltage(Volts.of(inputs.appliedVolts))
                    .angularPosition(Radians.of(inputs.angleRadians))
                    .angularVelocity(RadiansPerSecond.of(inputs.velocityRadiansPerSecond)),
                this
            )
        );
    }

    @Override
    public void periodic() {
        io.periodic();
        io.updateInputs(inputs);
        Logger.processInputs("Arm", inputs);

        // Software stops: don't let voltage control push the arm past 0 or 90 degrees
        if (applySoftwareStop && inputs.angleRadians >= ArmConstants.kMaxArmAngleRadians && inputs.appliedVolts > 0) {
            io.setVoltage(0);
        } else if (applySoftwareStop && inputs.angleRadians <= ArmConstants.kMinArmAngleRadians && inputs.appliedVolts < 0) {
            io.setVoltage(0);
        }

        Logger.recordOutput("Arm/AngleDegrees", Units.radiansToDegrees(inputs.angleRadians));
        Logger.recordOutput("Arm/PIDTargetDegrees", Units.radiansToDegrees(targetAngleRadians));
    }

    /* ######################################################################## */
    /* # Internal methods                                                     # */
    /* ######################################################################## */

    private void setVoltage(double volts, boolean softwareStop) {
        applySoftwareStop = softwareStop;
        targetAngleRadians = Double.NaN;
        io.setVoltage(volts);
    }

    /** Sends the arm PID a target angle, clamped to between 0 and 90 degrees */
    private void setPosition(double radians) {
        applySoftwareStop = true;
        targetAngleRadians = MathUtil.clamp(radians, ArmConstants.kMinArmAngleRadians, ArmConstants.kMaxArmAngleRadians);
        io.setPosition(targetAngleRadians);
    }

    /* ######################################################################## */
    /* # Getters                                                              # */
    /* ######################################################################## */

    @AutoLogOutput(key = "Arm/AtSetpoint")
    public boolean isAtSetpoint() {
        return !Double.isNaN(targetAngleRadians)
            && Math.abs(inputs.angleRadians - targetAngleRadians) <= ArmConstants.kArmAngleToleranceRadians;
    }

    public double getAngleRadians() {
        return inputs.angleRadians;
    }

    /* ######################################################################## */
    /* # Not commands (work while disabled)                                   # */
    /* ######################################################################## */

    /** Cuts power right away. Not a command, so it also works while disabled. */
    public void stopNow() {
        setVoltage(0, true);
    }

    /** Tells the arm PID to hold wherever the arm is right now. Not a command */
    public void holdCurrentPosition() {
        setPosition(inputs.angleRadians);
    }

    /* ######################################################################## */
    /* # Command factories                                                    # */
    /* ######################################################################## */

    /** Set the motor to a voltage with software stops enabled */
    public Command applyVoltage(double volts) {
        return runOnce(() -> setVoltage(volts, true));
    }

    /** Run the motor at the supplied voltage with software stops enabled */
    public Command runVoltage(DoubleSupplier volts) {
        return run(() -> setVoltage(volts.getAsDouble(), true));
    }

    /** Set the motor to a voltage with software stops disabled */
    public Command applyVoltageUnrestricted(double volts) {
        return runOnce(() -> setVoltage(volts, false));
    }

    /** Run the motor at the supplied voltage with software stops disabled */
    public Command runVoltageUnrestricted(DoubleSupplier volts) {
        return run(() -> setVoltage(volts.getAsDouble(), false));
    }

    /** Tells the arm to go to (and hold) an angle, then ends right away */
    public Command applyPosition(double radians) {
        return runOnce(() -> setPosition(radians));
    }

    /** Tells the arm to go to (and hold) the supplied angle ONCE and then ends */
    public Command applyPosition(DoubleSupplier radians) {
        return runOnce(() -> setPosition(radians.getAsDouble()));
    }

    /** Repeatedly tell the arm to go to an angle based on the supplier */
    public Command runPosition(DoubleSupplier radians) {
        return run(() -> setPosition(radians.getAsDouble()));
    }

    /** Moves the arm to an angle and ends once it gets there */
    public Command goToPosition(double radians) {
        return applyPosition(radians).andThen(Commands.waitUntil(atSetpoint));
    }

    /** Holds the arm wherever it is right now */
    public Command holdPosition() {
        return runOnce(this::holdCurrentPosition);
    }

    /** Moves the arm down to stowed (0 degrees) */
    public Command stow() {
        return applyPosition(ArmConstants.kStowedAngleRadians);
    }

    /** Moves the arm straight up (90 degrees) */
    public Command raise() {
        return applyPosition(ArmConstants.kUpAngleRadians);
    }

    /** Set the current position of the arm to stowed (0 degrees). Only use with the arm resting on its bottom stop! */
    public Command rezeroArm() {
        return Commands.runOnce(() -> {
            io.rezero(ArmConstants.kStowedAngleRadians);
            stopNow();
        });
    }

    public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
        return sysId.quasistatic(direction);
    }

    public Command sysIdDynamic(SysIdRoutine.Direction direction) {
        return sysId.dynamic(direction);
    }
}
