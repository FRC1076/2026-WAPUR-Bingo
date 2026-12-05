// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

package frc.robot.subsystems.yoinker;

import org.littletonrobotics.junction.AutoLog;

public interface YoinkerIO {
    @AutoLog
    public static class YoinkerIOInputs {
        public double appliedVolts = 0;
        public double currentAmps = 0;
        public double angleRadians = 0;
        public double velocityRadiansPerSecond = 0;
        public double motorTempDegC = 0;
    }

    // updates inputs for the yoinker
    public abstract void updateInputs(YoinkerIOInputs inputs);

    // changes voltage of the motor
    public abstract void setVoltage(double volts);

    // sets the target angle of the yoinker PID
    public abstract void setPosition(double radians);

    // sets the current yoinker angle to the given angle
    public abstract void rezero(double radians);

    public default void periodic() {}
}
