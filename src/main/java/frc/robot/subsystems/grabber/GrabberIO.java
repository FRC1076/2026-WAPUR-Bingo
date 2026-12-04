package frc.robot.subsystems.grabber;

import org.littletonrobotics.junction.AutoLog;

public interface GrabberIO {

    @AutoLog
    public static class GrabberIOInputs {
        public double appliedVoltage = 0;
        public double currentAmps = 0;
        public double motorTempDegreesC = 0;
    }

    public abstract void updateInputs (GrabberIOInputs inputs);
    public abstract void setVoltage(double volts);
    public abstract void stop();
    
}
