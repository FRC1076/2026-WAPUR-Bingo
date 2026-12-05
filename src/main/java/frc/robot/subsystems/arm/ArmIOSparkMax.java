// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

package frc.robot.subsystems.arm;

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

/** Arm with one NEO on a Spark MAX. The arm PID runs on the Spark MAX using the NEO's built-in encoder */
public class ArmIOSparkMax implements ArmIO {
    private final SparkMax m_motor;
    private final SparkMaxConfig m_motorConfig;
    private final RelativeEncoder m_encoder;
    private final SparkClosedLoopController m_closedLoopController;

    public ArmIOSparkMax() {
        m_motor = new SparkMax(ArmConstants.kCANId, MotorType.kBrushless);

        m_motorConfig = new SparkMaxConfig();

        // create motor configs
        m_motorConfig
            .inverted(ArmConstants.kMotorInverted)
            .idleMode(IdleMode.kBrake)
            .smartCurrentLimit(ArmConstants.kSmartCurrentLimit)
            .voltageCompensation(ArmConstants.kVoltageCompensation);

        // Encoder reads arm radians and rad/s instead of motor rotations and RPM
        m_motorConfig.encoder
            .positionConversionFactor(ArmConstants.kPositionConversionFactor)
            .velocityConversionFactor(ArmConstants.kVelocityConversionFactor);

        m_motorConfig.closedLoop
            .p(ArmConstants.kP)
            .i(ArmConstants.kI)
            .d(ArmConstants.kD)
            .feedbackSensor(FeedbackSensor.kPrimaryEncoder);

        // kCos holds the arm up against gravity. It's strongest when the arm is level (0) and zero when straight up (pi/2)
        m_motorConfig.closedLoop.feedForward
            .kS(ArmConstants.kS)
            .kV(ArmConstants.kV)
            .kA(ArmConstants.kA)
            .kCos(ArmConstants.kCos)
            .kCosRatio(ArmConstants.kCosRatio);

        // Smooth motion profile so the arm doesn't slam
        m_motorConfig.closedLoop.maxMotion
            .cruiseVelocity(ArmConstants.kCruiseVelocity)
            .maxAcceleration(ArmConstants.kMaxAccel)
            .allowedProfileError(ArmConstants.kAllowedProfileError);

        m_motorConfig.softLimit
            .forwardSoftLimit(ArmConstants.kMaxArmAngleRadians)
            .forwardSoftLimitEnabled(ArmConstants.kEnableSparkSoftLimits)
            .reverseSoftLimit(ArmConstants.kMinArmAngleRadians)
            .reverseSoftLimitEnabled(ArmConstants.kEnableSparkSoftLimits);

        m_motor.configure(m_motorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        m_encoder = m_motor.getEncoder();
        m_closedLoopController = m_motor.getClosedLoopController();

        // The NEO's encoder isn't absolute, so the arm must be at the starting angle when the robot turns on
        m_encoder.setPosition(ArmConstants.kStartingAngleRadians);
    }

    /** sets the arm's motor voltage */
    @Override
    public void setVoltage(double volts) {
        m_motor.setVoltage(volts);
    }

    /** Sets the setpoint of the arm PID controller */
    @Override
    public void setPosition(double radians) {
        m_closedLoopController.setSetpoint(radians, ControlType.kMAXMotionPositionControl);
    }

    @Override
    public void rezero(double radians) {
        m_encoder.setPosition(radians);
    }

    @Override
    public void updateInputs(ArmIOInputs inputs) {
        inputs.appliedVolts = m_motor.getAppliedOutput() * m_motor.getBusVoltage();
        inputs.currentAmps = m_motor.getOutputCurrent();
        inputs.angleRadians = m_encoder.getPosition();
        inputs.velocityRadiansPerSecond = m_encoder.getVelocity();
        inputs.motorTempDegC = m_motor.getMotorTemperature();
    }
}
