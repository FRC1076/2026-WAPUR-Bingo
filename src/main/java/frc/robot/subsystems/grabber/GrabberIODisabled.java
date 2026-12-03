package frc.robot.subsystems.grabber;

public class GrabberIODisabled implements GrabberIO {

    private double voltageTarget = 0.0;
    private double positionTarget = 0.0;
    private double velocityTarget = 0.0;

    public void updateInputs (GrabberIOInputs inputs) {
        inputs.appliedVolts = voltageTarget;
        inputs.positionRadians = positionTarget;

    }

    public void runVoltage(double volts) {
        voltageTarget = volts;
    }
    public void setPosition(double radians) {
        positionTarget = radians;
    }

    public void setVelocity(double radiansPerSecond) {
        velocityTarget = radiansPerSecond;
    }
    
}
