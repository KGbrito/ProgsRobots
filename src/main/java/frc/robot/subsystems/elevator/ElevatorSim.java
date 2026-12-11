package frc.robot.subsystems.elevator;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;

public final class ElevatorSim implements Elevator.IO {
  private static final double PERIOD_SECONDS = 0.02;
  private static final double MAX_SPEED_MPS = 0.10;
  private static final double SPEED_PER_VOLT = 0.08;
  private double positionMeters;
  private double voltage;

  @Override
  public boolean isReady() {
    return true;
  }

  @Override
  public double positionMeters() {
    return positionMeters;
  }

  @Override
  public void setVoltage(double volts) {
    voltage = volts;
  }

  @Override
  public void update() {
    if (DriverStation.isTeleopEnabled()) {
      double speed = MathUtil.clamp(voltage * SPEED_PER_VOLT, -MAX_SPEED_MPS, MAX_SPEED_MPS);
      positionMeters = Math.max(0.0, positionMeters + speed * PERIOD_SECONDS);
    }
  }
}
