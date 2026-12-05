package frc.robot.subsystems.grabber;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;

/** Grabber with one NEO on a Spark MAX */
public class GrabberIOSparkMax implements GrabberIO {
    private final SparkMax m_motor;
    private final SparkMaxConfig m_motorConfig;
    private final RelativeEncoder m_encoder;
    private final SparkClosedLoopController m_controller;

    public GrabberIOSparkMax() {
        m_motor = new SparkMax(GrabberConstants.kMotorCANID, MotorType.kBrushless);

        m_motorConfig = new SparkMaxConfig();

        m_motorConfig
            .inverted(GrabberConstants.kInverted)
            .idleMode(GrabberConstants.kIdleMode)
            .smartCurrentLimit(GrabberConstants.kCurrentLimit)
            .voltageCompensation(GrabberConstants.kVoltageCompensation);

        // Encoder reads grabber radians and rad/s instead of motor rotations and RPM
        m_motorConfig.encoder
            .positionConversionFactor(GrabberConstants.kPositionConversionFactor)
            .velocityConversionFactor(GrabberConstants.kVelocityConversionFactor);

        m_motorConfig.closedLoop
            .feedbackSensor(FeedbackSensor.kPrimaryEncoder);

        // Slot 0: velocity control
        m_motorConfig.closedLoop
            .pid(
                GrabberConstants.VelocityControl.kP,
                GrabberConstants.VelocityControl.kI,
                GrabberConstants.VelocityControl.kD,
                ClosedLoopSlot.kSlot0);
        m_motorConfig.closedLoop.feedForward
            .kS(GrabberConstants.VelocityControl.kS, ClosedLoopSlot.kSlot0)
            .kV(GrabberConstants.VelocityControl.kV, ClosedLoopSlot.kSlot0)
            .kA(GrabberConstants.VelocityControl.kA, ClosedLoopSlot.kSlot0);

        // Slot 1: position control
        m_motorConfig.closedLoop
            .pid(
                GrabberConstants.PositionControl.kP,
                GrabberConstants.PositionControl.kI,
                GrabberConstants.PositionControl.kD,
                ClosedLoopSlot.kSlot1);
        m_motorConfig.closedLoop.feedForward
            .kS(GrabberConstants.PositionControl.kS, ClosedLoopSlot.kSlot1);

        // Persist so the settings survive a brownout
        m_motor.configure(m_motorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        m_encoder = m_motor.getEncoder();
        m_controller = m_motor.getClosedLoopController();
    }

    @Override
    public void updateInputs(GrabberIOInputs inputs) {
        inputs.appliedVolts = m_motor.getAppliedOutput() * m_motor.getBusVoltage();
        inputs.currentAmps = m_motor.getOutputCurrent();
        inputs.positionRadians = m_encoder.getPosition();
        inputs.velocityRadPerSec = m_encoder.getVelocity();
        inputs.motorTempDegC = m_motor.getMotorTemperature();
    }

    @Override
    public void runVolts(double voltage) {
        m_motor.setVoltage(voltage);
    }

    @Override
    public void setPosition(double radians) {
        m_controller.setSetpoint(radians, ControlType.kPosition, ClosedLoopSlot.kSlot1);
    }

    @Override
    public void setVelocity(double radPerSec) {
        if (radPerSec == 0) {
            // Brake to a stop instead of having kS fight around zero
            runVolts(0);
        } else {
            m_controller.setSetpoint(radPerSec, ControlType.kVelocity, ClosedLoopSlot.kSlot0);
        }
    }
}
