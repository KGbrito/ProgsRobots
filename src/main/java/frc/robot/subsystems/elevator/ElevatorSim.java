package frc.robot.subsystems.elevator;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;

public final class ElevatorSim implements Elevator.IO {
  private static final double STEP_METERS = 0.01;
  private double positionMeters;
  private double targetMeters;

  @Override
  public boolean isReady() {
    return true;
  }

  @Override
  public double positionMeters() {
    return positionMeters;
  }

  @Override
  public void setPositionMeters(double meters) {
    targetMeters = meters;
  }

  @Override
  public void stop() {
    targetMeters = positionMeters;
  }

  @Override
  public void update() {
    if (DriverStation.isTeleopEnabled()) {
      positionMeters += MathUtil.clamp(targetMeters - positionMeters, -STEP_METERS, STEP_METERS);
    }
  }
}
