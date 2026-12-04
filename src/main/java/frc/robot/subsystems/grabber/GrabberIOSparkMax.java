package frc.robot.subsystems.grabber;

import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;

import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;

public class GrabberIOSparkMax implements GrabberIO {
    private final SparkMax m_motor;

    private final SparkClosedLoopController m_PidController;

    private final RelativeEncoder m_encoder;

    public GrabberIOSparkMax() {
        m_motor = new SparkMax(GrabberConstants.kID, MotorType.kBrushless);
        
        SparkMaxConfig m_config = new SparkMaxConfig();

        m_config
            .inverted(GrabberConstants.kInverted)
            .idleMode(GrabberConstants.kIdleModeSparkMax)
            .smartCurrentLimit( GrabberConstants.kCurrentLimit);

        m_config.encoder
            .positionConversionFactor( GrabberConstants.kPositionFactor)
            .velocityConversionFactor( GrabberConstants.kVelocityFactor);

        m_config.closedLoop
            .p( GrabberConstants.kP)
            .i( GrabberConstants.kI)
            .d( GrabberConstants.kD)
            .feedbackSensor(FeedbackSensor.kPrimaryEncoder);
        
        m_config.closedLoop.feedForward
            .kS( GrabberConstants.kS)
            .kV( GrabberConstants.kV)
            .kA( GrabberConstants.kA);

        m_config.closedLoop.maxMotion
            .maxAcceleration( GrabberConstants.kMaxAcceleration)
            .allowedProfileError( GrabberConstants.kAllowedProfileError);

        m_config.softLimit
            .forwardSoftLimitEnabled(false)
            .reverseSoftLimitEnabled(false);
        
        m_motor.configure(m_config, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);

        m_PidController = m_motor.getClosedLoopController();

        m_encoder = m_motor.getEncoder();
    }

    @Override
    public void setVoltage(double volts) {
        m_motor.setVoltage(volts);
    }

    @Override
    public void setVelocity(double radPerSec) {
        m_PidController.setSetpoint(radPerSec, ControlType.kVelocity);
    }

    @Override
    public void updateInputs(GrabberIOInputs inputs) {
        inputs.appliedVoltage = m_motor.getAppliedOutput() * m_motor.getBusVoltage();
        inputs.currentAmps = m_motor.getOutputCurrent();
        inputs.motorTempDegreesC = m_motor.getMotorTemperature();
    }

    @Override 
    public void stop() {
        m_motor.setVoltage(0);
    }
    
}
