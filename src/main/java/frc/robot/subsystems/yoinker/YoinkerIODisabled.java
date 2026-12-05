// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

package frc.robot.subsystems.yoinker;

/** Fake IO layer used when the robot isn't real (replay). Doesn't touch any hardware. */
public class YoinkerIODisabled implements YoinkerIO {
    private double appliedVoltage = 0;
    private double positionTargetRadians = YoinkerConstants.kStartingAngleRadians;

    @Override
    public void setVoltage(double volts) {
        appliedVoltage = volts;
    }

    @Override
    public void setPosition(double radians) {
        positionTargetRadians = radians;
    }

    @Override
    public void rezero(double radians) {
        positionTargetRadians = radians;
    }

    @Override
    public void updateInputs(YoinkerIOInputs inputs) {
        inputs.appliedVolts = appliedVoltage;
        inputs.angleRadians = positionTargetRadians;
    }
}
