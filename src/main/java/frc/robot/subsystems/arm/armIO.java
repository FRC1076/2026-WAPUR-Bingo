package frc.robot.subsystems.arm;

import org.littletonrobotics.junction.AutoLog;

public interface armIO {
    @AutoLog
    public static class armIOInputs {
        public double angleRadians = 0;
        public double appliedVolts = 0;
        public double currentAmps = 0;
    }
    
    public abstract void updateInputs(armIOInputs inputs);

    public abstract void setPostion(double radians);

    public abstract void setVolts(double volts);

    public abstract void rezero();

    
}
