// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

package frc.robot.subsystems.arm;

import org.littletonrobotics.junction.AutoLog;

public interface ArmIO {
    @AutoLog
    public static class ArmIOInputs {
        public double appliedVolts = 0;
        public double currentAmps = 0;
        public double angleRadians = 0;
        public double velocityRadiansPerSecond = 0;
        public double motorTempDegC = 0;
    }

    // updates inputs for the arm
    public abstract void updateInputs(ArmIOInputs inputs);

    // changes voltage of the motor
    public abstract void setVoltage(double volts);

    // sets the target angle of the arm PID
    public abstract void setPosition(double radians);

    // sets the current arm angle to the given angle
    public abstract void rezero(double radians);

    public default void periodic() {}
}
