package frc.robot.subsystems.elevator;

import frc.robot.subsystems.NeoEndStops;

public final class ElevatorNeo implements Elevator.IO {
  private final NeoEndStops motor;
  private final double metersPerRotation;
  private double zeroRotations = Double.NaN;
  private double measuredRotations = Double.NaN;

  public ElevatorNeo(NeoEndStops motor, double metersPerRotation) {
    this.motor = motor;
    this.metersPerRotation = metersPerRotation;
  }

  @Override
  public void update() {
    measuredRotations = motor.rotations();
    if (motor.ready() && motor.lowerPressed() && Double.isFinite(measuredRotations)) {
      zeroRotations = measuredRotations;
    }
  }

  @Override
  public boolean isReady() {
    return motor.ready() && Double.isFinite(positionMeters());
  }

  @Override
  public double positionMeters() {
    return (measuredRotations - zeroRotations) * metersPerRotation;
  }

  @Override
  public void setVoltage(double volts) {
    motor.setVoltage(isReady() ? volts : 0.0);
  }
}
