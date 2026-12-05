package frc.robot.subsystems.arm;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

public class armIONeo implements armIO {
    private final SparkMax m_motor;

    private final SparkMaxConfig m_config;
    private final RelativeEncoder m_alernetEncoder;

    private final SparkClosedLoopController m_ClosedLoopController;

    public armIONeo() {
        m_leadMotor = new SparkMax(armConstants.canID, MotorType.kBrushless);

        m_config = new SparkMaxConfig();

        m_config.
            .inverted(armConstants.kMotorInverted)
            .idleMode(IdleMode.kBrake)
            .smartCurrentLimit((int) armConstants.kSmartCurrentLimt);

        m_config.encoder
            .positionConversionFactor(armConstants.kPostionRelativeEncoderConversionFactor)
            .velocityConversionFactor(armConstants.kVelocityConversionFactor);

        m_config.alternateEncoder
            .setSparkMaxDataPortConfig()
            .countsPerRevolution(armConstants.countsPerRevolution)
            .inverted(armConstants.altEncoderInverted)
            .positionConversionFactor(armConstants.kPostionRelativeEncoderConversionFactor)
            .velocityConversionFactor(armConstants.kVelocityConversionFactor);

        m_config.closedLoop
            .p(armConstants.kP)
            .I(armConstants.kI)
            .D(armConstants.kD)
            .feedbackSensor(FeedbackSensor.kPrimaryEncoder);

        m_config.closedLoop.feedForward
            .kS(armConstants.kS)
            .kV(armConstants.kV)
            .kA(armConstants.kA)
            .kCos(armConstants.kCos)
            .kCosRatio(armConstants.kCosRatio);

        m_config.closedLoop.maxMotion
            .cruiseVelocity(armConstants.kCruiseVelocity)
            .maxAcceleration(armConstants.kMaxAcceleration)
            .allowedProfileError(0.01);

        



    }

}