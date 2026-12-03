package frc.robot.subsystems.drive;

import org.littletonrobotics.junction.AutoLog;

import edu.wpi.first.math.geometry.Rotation2d;

public interface GyroIO {

    @AutoLog
    public static class GyroInputs {
        public boolean connected = false;
        public Rotation2d yawPostion = new Rotation2d();
        public double yawVelocityRadPerSec = 0.0;
        public double [] odometryYawTimestamps = new double[] {};
        public Rotation2d[] odometryYawPositions = new Rotation2d[] {};

    }

    /* Updates inputs */
    public abstract void updateInputs(GyroInputs Inputs);

    /* Resets the gyro */
    public abstract void reset();
}