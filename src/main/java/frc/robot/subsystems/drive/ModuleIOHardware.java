// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

// The contents of this file are based off those of
// team 6328 Mechanical Advantage's Spark Swerve Template

package frc.robot.subsystems.drive;

import static frc.robot.subsystems.drive.DriveConstants.kOdometryUpdateFrequency;

import java.util.ArrayList;
import java.util.concurrent.ConcurrentLinkedQueue;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkClosedLoopController.ArbFFUnits;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.Angle;
import frc.robot.Constants.CANConstants;
import frc.robot.subsystems.drive.DriveConstants.ModuleConstants.Common.Drive;
import frc.robot.subsystems.drive.DriveConstants.ModuleConstants.Common.Turn;
import frc.robot.subsystems.drive.DriveConstants.ModuleConstants.ModuleConfig;
import frc.robot.utils.SignalUtils;

/** Swerve module with a NEO drive motor, a NEO turn motor (both on Spark MAXes), and a CANcoder */
public class ModuleIOHardware implements ModuleIO {
    private final SparkMax m_turnMotor;
    private final SparkClosedLoopController m_turnPID;
    private final RelativeEncoder m_turnRelEncoder;

    private final SparkMax m_driveMotor;
    private final SparkClosedLoopController m_drivePID;
    private final RelativeEncoder m_driveRelEncoder;

    private final CANcoder m_turnEncoder;
    private final StatusSignal<Angle> turnAbsolutePosition;

    private final ConcurrentLinkedQueue<Long> timestampQueue;
    private final ConcurrentLinkedQueue<Double> drivePositionQueue;
    private final ConcurrentLinkedQueue<Double> turnPositionQueue;

    private final ArrayList<Long> timestampBuffer = new ArrayList<>();
    private final ArrayList<Double> drivePositionBuffer = new ArrayList<>();
    private final ArrayList<Double> turnPositionBuffer = new ArrayList<>();

    public ModuleIOHardware(ModuleConfig config) {
        m_turnMotor = new SparkMax(config.TurnPort, MotorType.kBrushless);
        m_turnRelEncoder = m_turnMotor.getEncoder();
        m_turnPID = m_turnMotor.getClosedLoopController();

        m_driveMotor = new SparkMax(config.DrivePort, MotorType.kBrushless);
        m_driveRelEncoder = m_driveMotor.getEncoder();
        m_drivePID = m_driveMotor.getClosedLoopController();

        // Absolute encoder
        m_turnEncoder = new CANcoder(config.EncoderPort, CANConstants.kRioBus);
        CANcoderConfiguration encoderConfig = new CANcoderConfiguration();
        encoderConfig.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.5; // Report -0.5 to 0.5 rotations
        encoderConfig.MagnetSensor.MagnetOffset = config.EncoderOffsetRots;
        m_turnEncoder.getConfigurator().apply(encoderConfig);
        turnAbsolutePosition = m_turnEncoder.getAbsolutePosition();
        turnAbsolutePosition.waitForUpdate(0.25);

        // Turn motor
        SparkMaxConfig turnConfig = new SparkMaxConfig();
        turnConfig
            .inverted(Turn.Inverted)
            .idleMode(IdleMode.kBrake)
            .smartCurrentLimit(Turn.CurrentLimit)
            .voltageCompensation(Turn.VoltageCompensation);
        turnConfig.encoder
            .positionConversionFactor(Turn.RelativePositionConversionFactor)
            .velocityConversionFactor(Turn.VelocityConversionFactor);
        turnConfig.closedLoop
            .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
            .pid(Turn.kP, Turn.kI, Turn.kD)
            .positionWrappingEnabled(true)
            .positionWrappingInputRange(-Math.PI, Math.PI);
        turnConfig.signals
            .primaryEncoderPositionAlwaysOn(true)
            .primaryEncoderPositionPeriodMs((int) (1000 / kOdometryUpdateFrequency))
            .primaryEncoderVelocityAlwaysOn(true)
            .primaryEncoderVelocityPeriodMs(20)
            .appliedOutputPeriodMs(20)
            .busVoltagePeriodMs(20)
            .outputCurrentPeriodMs(20);
        m_turnMotor.configure(turnConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        resetTurnRelativeEncoder();

        // Drive motor
        SparkMaxConfig driveConfig = new SparkMaxConfig();
        driveConfig
            .inverted(Drive.Inverted)
            .idleMode(IdleMode.kBrake)
            .smartCurrentLimit(Drive.CurrentLimit)
            .voltageCompensation(Drive.VoltageCompensation);
        driveConfig.encoder
            .positionConversionFactor(Drive.PositionConversionFactor)
            .velocityConversionFactor(Drive.VelocityConversionFactor);
        driveConfig.closedLoop
            .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
            .pid(Drive.kP, Drive.kI, Drive.kD);
        driveConfig.signals
            .primaryEncoderPositionAlwaysOn(true)
            .primaryEncoderPositionPeriodMs((int) (1000 / kOdometryUpdateFrequency))
            .primaryEncoderVelocityAlwaysOn(true)
            .primaryEncoderVelocityPeriodMs(20)
            .appliedOutputPeriodMs(20)
            .busVoltagePeriodMs(20)
            .outputCurrentPeriodMs(20);
        m_driveMotor.configure(driveConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        m_driveRelEncoder.setPosition(0.0);

        // Register high-frequency odometry signals
        timestampQueue = OdometryThread.getInstance().makeTimestampQueue();
        drivePositionQueue = OdometryThread.getInstance().registerSignal(SignalUtils.getSparkMaxPositionSignal(m_driveMotor));
        OdometryThread.getInstance().registerErrorSignal(SignalUtils.getSparkMaxErrorSignal(m_driveMotor));
        turnPositionQueue = OdometryThread.getInstance().registerSignal(SignalUtils.getSparkMaxPositionSignal(m_turnMotor));
        OdometryThread.getInstance().registerErrorSignal(SignalUtils.getSparkMaxErrorSignal(m_turnMotor));
    }

    @Override
    public void periodic() {
        turnAbsolutePosition.refresh();
    }

    @Override
    public void updateInputs(ModuleIOInputs inputs) {
        inputs.drivePositionMeters = m_driveRelEncoder.getPosition();
        inputs.driveVelocityMetersPerSec = m_driveRelEncoder.getVelocity();
        inputs.driveAppliedVolts = m_driveMotor.getBusVoltage() * m_driveMotor.getAppliedOutput();
        inputs.driveCurrentAmps = m_driveMotor.getOutputCurrent();

        inputs.turnAbsolutePositionRadians = turnAbsolutePosition.getValueAsDouble() * Turn.AbsolutePositionConversionFactor;
        inputs.turnPosition = m_turnRelEncoder.getPosition();
        inputs.turnVelocityRadiansPerSecond = m_turnRelEncoder.getVelocity();
        inputs.turnAppliedVolts = m_turnMotor.getBusVoltage() * m_turnMotor.getAppliedOutput();
        inputs.turnCurrentAmps = m_turnMotor.getOutputCurrent();

        // Should be called after OdometryThread.poll() in the main thread
        int samples = OdometryThread.getInstance().sampleCount;
        OdometryThread.safeDrain(timestampQueue, timestampBuffer, samples);
        OdometryThread.safeDrain(drivePositionQueue, drivePositionBuffer, samples);
        OdometryThread.safeDrain(turnPositionQueue, turnPositionBuffer, samples);
        inputs.odometryTimestamps = timestampBuffer.stream().mapToDouble((Long value) -> value / 1e6).toArray();
        inputs.odometryDrivePositionsMeters = drivePositionBuffer.stream().mapToDouble((Double value) -> value).toArray();
        inputs.odometryTurnPositions = turnPositionBuffer.stream().map((Double value) -> Rotation2d.fromRadians(value)).toArray(Rotation2d[]::new);
        timestampBuffer.clear();
        drivePositionBuffer.clear();
        turnPositionBuffer.clear();
    }

    @Override
    public void setDriveVolts(double volts) {
        m_driveMotor.setVoltage(volts);
    }

    @Override
    public void setTurnVolts(double volts) {
        m_turnMotor.setVoltage(volts);
    }

    @Override
    public void resetTurnRelativeEncoder() {
        m_turnRelEncoder.setPosition(turnAbsolutePosition.getValueAsDouble() * Turn.AbsolutePositionConversionFactor);
    }

    @Override
    public void setDriveVelocity(double velocityMetersPerSec, double FFVolts) {
        m_drivePID.setSetpoint(velocityMetersPerSec, ControlType.kVelocity, ClosedLoopSlot.kSlot0, FFVolts, ArbFFUnits.kVoltage);
    }

    @Override
    public void setTurnPosition(double positionRadians, double FFVolts) {
        m_turnPID.setSetpoint(MathUtil.angleModulus(positionRadians), ControlType.kPosition, ClosedLoopSlot.kSlot0, FFVolts, ArbFFUnits.kVoltage);
    }
}
