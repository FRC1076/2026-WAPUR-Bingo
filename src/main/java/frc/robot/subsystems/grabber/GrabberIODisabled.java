package frc.robot.subsystems.grabber;

public class GrabberIODisabled implements GrabberIO {

    private double voltageTarget = 0.0;

    public void updateInputs (GrabberIOInputs inputs) {
        inputs.appliedVoltage = voltageTarget;

    }

    @Override
    public void setVoltage(double volts) {
        voltageTarget = volts;
    }
    
    @Override
    public void stop() {
        voltageTarget = 0;
    }
}
