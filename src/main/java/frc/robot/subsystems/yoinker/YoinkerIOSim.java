// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

package frc.robot.subsystems.yoinker;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import frc.robot.subsystems.yoinker.YoinkerConstants.YoinkerSimConstants;

/** Physics sim of the yoinker. Uses a profiled PID on the RIO to act like the Spark MAX's MAXMotion */
public class YoinkerIOSim implements YoinkerIO {
    private final SingleJointedArmSim m_yoinkerSim = new SingleJointedArmSim(
        DCMotor.getNEO(1),
        YoinkerConstants.kGearRatio,
        SingleJointedArmSim.estimateMOI(YoinkerSimConstants.kYoinkerLengthMeters, YoinkerSimConstants.kYoinkerMassKg),
        YoinkerSimConstants.kYoinkerLengthMeters,
        YoinkerConstants.kMinYoinkerAngleRadians,
        YoinkerConstants.kMaxYoinkerAngleRadians,
        true,
        YoinkerConstants.kStartingAngleRadians
    );

    private final ProfiledPIDController m_controller = new ProfiledPIDController(
        YoinkerSimConstants.kP,
        YoinkerSimConstants.kI,
        YoinkerSimConstants.kD,
        new TrapezoidProfile.Constraints(YoinkerConstants.kCruiseVelocity, YoinkerConstants.kMaxAccel)
    );
    private final ArmFeedforward m_feedforward = new ArmFeedforward(0, YoinkerSimConstants.kG, 0);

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
            m_controller.reset(getAngle(), m_yoinkerSim.getVelocityRadPerSec());
        }
        closedLoop = true;
        m_controller.setGoal(radians);
    }

    @Override
    public void rezero(double radians) {
        angleOffsetRadians = radians - m_yoinkerSim.getAngleRads();
    }

    private double getAngle() {
        return m_yoinkerSim.getAngleRads() + angleOffsetRadians;
    }

    @Override
    public void updateInputs(YoinkerIOInputs inputs) {
        if (closedLoop) {
            double pidVolts = m_controller.calculate(getAngle());
            appliedVolts = pidVolts + m_feedforward.calculate(m_controller.getSetpoint().position, 0);
        }

        appliedVolts = MathUtil.clamp(appliedVolts, -12, 12);
        m_yoinkerSim.setInputVoltage(appliedVolts);
        m_yoinkerSim.update(0.02);

        inputs.appliedVolts = appliedVolts;
        inputs.currentAmps = Math.abs(m_yoinkerSim.getCurrentDrawAmps());
        inputs.angleRadians = getAngle();
        inputs.velocityRadiansPerSecond = m_yoinkerSim.getVelocityRadPerSec();
    }
}
