// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

package frc.robot.subsystems.yoinker;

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

public class YoinkerSubsystem extends SubsystemBase {
    private final YoinkerIO io;
    private final YoinkerIOInputsAutoLogged inputs = new YoinkerIOInputsAutoLogged();
    private final SysIdRoutine sysId;

    private boolean applySoftwareStop = false;

    /** The angle the yoinker PID is trying to reach. NaN when the yoinker is in voltage control */
    private double targetAngleRadians = Double.NaN;

    /** True when the yoinker PID has a target and the yoinker is within tolerance of it */
    public final Trigger atSetpoint = new Trigger(this::isAtSetpoint);

    public YoinkerSubsystem(YoinkerIO io) {
        this.io = io;

        sysId = new SysIdRoutine(
            new SysIdRoutine.Config(
                Volts.per(Second).of(0.5), Volts.of(2), null,
                (state) -> Logger.recordOutput("Yoinker/SysIDState", state.toString())
            ),
            new SysIdRoutine.Mechanism(
                (voltage) -> setVoltage(voltage.in(Volts), false),
                (log) ->
                    log.motor("Yoinker Neo")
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
        Logger.processInputs("Yoinker", inputs);

        // Software stops: don't let voltage control push the yoinker past 0 or 90 degrees
        if (applySoftwareStop && inputs.angleRadians >= YoinkerConstants.kMaxYoinkerAngleRadians && inputs.appliedVolts > 0) {
            io.setVoltage(0);
        } else if (applySoftwareStop && inputs.angleRadians <= YoinkerConstants.kMinYoinkerAngleRadians && inputs.appliedVolts < 0) {
            io.setVoltage(0);
        }

        Logger.recordOutput("Yoinker/AngleDegrees", Units.radiansToDegrees(inputs.angleRadians));
        Logger.recordOutput("Yoinker/PIDTargetDegrees", Units.radiansToDegrees(targetAngleRadians));
    }

    /* ######################################################################## */
    /* # Internal methods                                                     # */
    /* ######################################################################## */

    private void setVoltage(double volts, boolean softwareStop) {
        applySoftwareStop = softwareStop;
        targetAngleRadians = Double.NaN;
        io.setVoltage(volts);
    }

    /** Sends the yoinker PID a target angle, clamped to between 0 and 90 degrees */
    private void setPosition(double radians) {
        applySoftwareStop = true;
        targetAngleRadians = MathUtil.clamp(radians, YoinkerConstants.kMinYoinkerAngleRadians, YoinkerConstants.kMaxYoinkerAngleRadians);
        io.setPosition(targetAngleRadians);
    }

    /* ######################################################################## */
    /* # Getters                                                              # */
    /* ######################################################################## */

    @AutoLogOutput(key = "Yoinker/AtSetpoint")
    public boolean isAtSetpoint() {
        return !Double.isNaN(targetAngleRadians)
            && Math.abs(inputs.angleRadians - targetAngleRadians) <= YoinkerConstants.kYoinkerAngleToleranceRadians;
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

    /** Tells the yoinker PID to hold wherever the yoinker is right now. Not a command */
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

    /** Tells the yoinker to go to (and hold) an angle, then ends right away */
    public Command applyPosition(double radians) {
        return runOnce(() -> setPosition(radians));
    }

    /** Tells the yoinker to go to (and hold) the supplied angle ONCE and then ends */
    public Command applyPosition(DoubleSupplier radians) {
        return runOnce(() -> setPosition(radians.getAsDouble()));
    }

    /** Repeatedly tell the yoinker to go to an angle based on the supplier */
    public Command runPosition(DoubleSupplier radians) {
        return run(() -> setPosition(radians.getAsDouble()));
    }

    /** Moves the yoinker to an angle and ends once it gets there */
    public Command goToPosition(double radians) {
        return applyPosition(radians).andThen(Commands.waitUntil(atSetpoint));
    }

    /** Holds the yoinker wherever it is right now */
    public Command holdPosition() {
        return runOnce(this::holdCurrentPosition);
    }

    /** Moves the yoinker down to stowed (0 degrees) */
    public Command stow() {
        return applyPosition(YoinkerConstants.kStowedAngleRadians);
    }

    /** Moves the yoinker straight up (90 degrees) */
    public Command raise() {
        return applyPosition(YoinkerConstants.kUpAngleRadians);
    }

    /** Set the current position of the yoinker to stowed (0 degrees). Only use with the yoinker resting on its bottom stop! */
    public Command rezeroYoinker() {
        return Commands.runOnce(() -> {
            io.rezero(YoinkerConstants.kStowedAngleRadians);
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
