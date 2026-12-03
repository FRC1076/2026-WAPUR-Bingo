package frc.robot.subsystems.drive;

/** Gyro IO used when there is no gyro (sim, replay, or drivetrain disabled) */
public class GyroIODisabled implements GyroIO {
    @Override
    public void updateInputs(GyroIOInputs inputs) {
        inputs.connected = false;
    }

    @Override
    public void reset() {}
}
