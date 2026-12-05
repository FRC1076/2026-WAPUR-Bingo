// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

package frc.robot.subsystems.arm;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import frc.robot.subsystems.arm.ArmConstants.ArmSimConstants;

/** Physics sim of the arm. Uses a profiled PID on the RIO to act like the Spark MAX's MAXMotion */
public class ArmIOSim implements ArmIO {
    private final SingleJointedArmSim m_armSim = new SingleJointedArmSim(
        DCMotor.getNEO(1),
        ArmConstants.kGearRatio,
        SingleJointedArmSim.estimateMOI(ArmSimConstants.kArmLengthMeters, ArmSimConstants.kArmMassKg),
        ArmSimConstants.kArmLengthMeters,
        ArmConstants.kMinArmAngleRadians,
        ArmConstants.kMaxArmAngleRadians,
        true,
        ArmConstants.kStartingAngleRadians
    );

    private final ProfiledPIDController m_controller = new ProfiledPIDController(
        ArmSimConstants.kP,
        ArmSimConstants.kI,
        ArmSimConstants.kD,
        new TrapezoidProfile.Constraints(ArmConstants.kCruiseVelocity, ArmConstants.kMaxAccel)
    );
    private final ArmFeedforward m_feedforward = new ArmFeedforward(0, ArmSimConstants.kG, 0);

    private boolean closedLoop = false;
    private double appliedVolts = 0;
    private double angleOffsetRadians = 0; // so rezero() works in sim

    @Override
    public void setVoltage(double volts) {
        closedLoop = false;
        appliedVolts = volts;
    }

    @Override
    public void setPosition(double radians) {
        if (!closedLoop) {
            m_controller.reset(getAngle(), m_armSim.getVelocityRadPerSec());
        }
        closedLoop = true;
        m_controller.setGoal(radians);
    }

    @Override
    public void rezero(double radians) {
        angleOffsetRadians = radians - m_armSim.getAngleRads();
    }

    private double getAngle() {
        return m_armSim.getAngleRads() + angleOffsetRadians;
    }

    @Override
    public void updateInputs(ArmIOInputs inputs) {
        if (closedLoop) {
            double pidVolts = m_controller.calculate(getAngle());
            appliedVolts = pidVolts + m_feedforward.calculate(m_controller.getSetpoint().position, 0);
        }

        appliedVolts = MathUtil.clamp(appliedVolts, -12, 12);
        m_armSim.setInputVoltage(appliedVolts);
        m_armSim.update(0.02);

        inputs.appliedVolts = appliedVolts;
        inputs.currentAmps = Math.abs(m_armSim.getCurrentDrawAmps());
        inputs.angleRadians = getAngle();
        inputs.velocityRadiansPerSecond = m_armSim.getVelocityRadPerSec();
    }
}
