// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

package frc.robot.subsystems.yoinker;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

/** Yoinker with one NEO on a Spark MAX. The yoinker PID runs on the Spark MAX using the NEO's built-in encoder */
public class YoinkerIOSparkMax implements YoinkerIO {
    private final SparkMax m_motor;
    private final SparkMaxConfig m_motorConfig;
    private final RelativeEncoder m_encoder;
    private final SparkClosedLoopController m_closedLoopController;

    public YoinkerIOSparkMax() {
        m_motor = new SparkMax(YoinkerConstants.kCANId, MotorType.kBrushless);

        m_motorConfig = new SparkMaxConfig();

        // create motor configs
        m_motorConfig
            .inverted(YoinkerConstants.kMotorInverted)
            .idleMode(IdleMode.kBrake)
            .smartCurrentLimit(YoinkerConstants.kSmartCurrentLimit)
            .voltageCompensation(YoinkerConstants.kVoltageCompensation);

        // Encoder reads yoinker radians and rad/s instead of motor rotations and RPM
        m_motorConfig.encoder
            .positionConversionFactor(YoinkerConstants.kPositionConversionFactor)
            .velocityConversionFactor(YoinkerConstants.kVelocityConversionFactor);

        m_motorConfig.closedLoop
            .p(YoinkerConstants.kP)
            .i(YoinkerConstants.kI)
            .d(YoinkerConstants.kD)
            .feedbackSensor(FeedbackSensor.kPrimaryEncoder);

        // kCos holds the yoinker up against gravity. It's strongest when the yoinker is level (0) and zero when straight up (pi/2)
        m_motorConfig.closedLoop.feedForward
            .kS(YoinkerConstants.kS)
            .kV(YoinkerConstants.kV)
            .kA(YoinkerConstants.kA)
            .kCos(YoinkerConstants.kCos)
            .kCosRatio(YoinkerConstants.kCosRatio);

        // Smooth motion profile so the yoinker doesn't slam
        m_motorConfig.closedLoop.maxMotion
            .cruiseVelocity(YoinkerConstants.kCruiseVelocity)
            .maxAcceleration(YoinkerConstants.kMaxAccel)
            .allowedProfileError(YoinkerConstants.kAllowedProfileError);

        m_motorConfig.softLimit
            .forwardSoftLimit(YoinkerConstants.kMaxYoinkerAngleRadians)
            .forwardSoftLimitEnabled(YoinkerConstants.kEnableSparkSoftLimits)
            .reverseSoftLimit(YoinkerConstants.kMinYoinkerAngleRadians)
            .reverseSoftLimitEnabled(YoinkerConstants.kEnableSparkSoftLimits);

        m_motor.configure(m_motorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        m_encoder = m_motor.getEncoder();
        m_closedLoopController = m_motor.getClosedLoopController();

        // The NEO's encoder isn't absolute, so the yoinker must be at the starting angle when the robot turns on
        m_encoder.setPosition(YoinkerConstants.kStartingAngleRadians);
    }

    /** sets the yoinker's motor voltage */
    @Override
    public void setVoltage(double volts) {
        m_motor.setVoltage(volts);
    }

    /** Sets the setpoint of the yoinker PID controller */
    @Override
    public void setPosition(double radians) {
        m_closedLoopController.setSetpoint(radians, ControlType.kMAXMotionPositionControl);
    }

    @Override
    public void rezero(double radians) {
        m_encoder.setPosition(radians);
    }

    @Override
    public void updateInputs(YoinkerIOInputs inputs) {
        inputs.appliedVolts = m_motor.getAppliedOutput() * m_motor.getBusVoltage();
        inputs.currentAmps = m_motor.getOutputCurrent();
        inputs.angleRadians = m_encoder.getPosition();
        inputs.velocityRadiansPerSecond = m_encoder.getVelocity();
        inputs.motorTempDegC = m_motor.getMotorTemperature();
    }
}
