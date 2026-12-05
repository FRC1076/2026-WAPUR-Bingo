package frc.robot.subsystems.grabber;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;

public class GrabberSubsystem extends SubsystemBase {
    private final GrabberIO io;
    private final GrabberIOInputsAutoLogged inputs = new GrabberIOInputsAutoLogged();

    public final Trigger voltageApplied =
        new Trigger(() -> Math.abs(inputs.appliedVolts) > GrabberConstants.kVoltageAppliedThreshold);

    public GrabberSubsystem(GrabberIO io) {
        this.io = io;
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Grabber", inputs);
    }

    /** Runs the grabber at the given voltage, and stops it when the command ends */
    public Command runVoltage(double volts) {
        return startEnd(
            () -> io.runVolts(volts),
            () -> io.runVolts(0.0)
        );
    }

    /** Sets the grabber's voltage. Keeps running after the command ends! */
    public Command applyVoltage(double volts) {
        return runOnce(() -> io.runVolts(volts));
    }

    /** Runs the grabber at the given velocity, and stops it when the command ends */
    public Command runVelocity(double radPerSec) {
        return startEnd(
            () -> io.setVelocity(radPerSec),
            () -> io.runVolts(0.0)
        );
    }

    /** Tells the grabber to go to (and hold) the given position */
    public Command applyPosition(double radians) {
        return runOnce(() -> io.setPosition(radians));
    }

    /** Runs the grabber inward while held, and stops it when released */
    public Command intake() {
        return runVoltage(GrabberConstants.kIntakeVolts);
    }

    /** Runs the grabber outward while held, and stops it when released */
    public Command outtake() {
        return runVoltage(GrabberConstants.kOuttakeVolts);
    }

    /** Cuts power right away. Not a command, so it also works while disabled. */
    public void stopNow() {
        io.runVolts(0.0);
    }

    /** Stops the grabber's motor */
    public Command stop() {
        return runOnce(() -> io.runVolts(0.0));
    }

    public double getPositionRadians() {
        return inputs.positionRadians;
    }

    public double getVelocityRadPerSec() {
        return inputs.velocityRadPerSec;
    }
}
