package frc.robot.subsystems.grabber;

public class GrabberIODisabled implements GrabberIO {

    private double voltageTarget = 0.0;
    private double positionTarget = 0.0;
    private double velocityTarget = 0.0;

    public void updateInputs (GrabberIOInputs inputs) {
        inputs.appliedVoltage = voltageTarget;
        inputs.positionRadians = positionTarget;

    }

    @Override
    public void setVoltage(double volts) {
        voltageTarget = volts;
    }

    @Override
    public void setPosition(double radians) {
        positionTarget = radians;
    }

    @Override
    public void setVelocity(double radiansPerSecond) {
        velocityTarget = radiansPerSecond;
    }
    
    @Override
    public void stop() {
        velocityTarget = 0;
    }
}
