package frc.robot.subsystems.elevator;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public final class Elevator extends SubsystemBase {
  public interface IO {
    // O adaptador real só fica pronto após validar feedback, referência e limites.
    default boolean isReady() { return false; }
    default double positionMeters() { return Double.NaN; }
    default void setPositionMeters(double meters) {}
    default void stop() {}
    default void update() {}
  }

  // Janela inicial de bancada, medida a partir do zero calibrado do carro.
  private static final double MAX_TRAVEL_METERS = 0.12;
  private static final double LEVEL_ONE_METERS = 0.05;
  private static final double LEVEL_TWO_METERS = 0.10;
  private static final double MAX_REFERENCE_SPEED_MPS = 0.025;

  private final IO io;
  private double targetMeters = Double.NaN;
  private double referenceMeters = Double.NaN;

  public Elevator(IO io) {
    this.io = io;
  }

  public Command levelOne() {
    return runOnce(() -> requestHeight(LEVEL_ONE_METERS)).withName("ElevatorLevelOne");
  }

  public Command levelTwo() {
    return runOnce(() -> requestHeight(LEVEL_TWO_METERS)).withName("ElevatorLevelTwo");
  }

  private boolean canTrackPosition(double measuredMeters) {
    return io.isReady() && Double.isFinite(measuredMeters)
        && measuredMeters >= 0.0 && measuredMeters <= MAX_TRAVEL_METERS;
  }

  private void requestHeight(double meters) {
    double measuredMeters = io.positionMeters();
    if (!DriverStation.isTeleopEnabled() || !canTrackPosition(measuredMeters)) {
      DriverStation.reportWarning("Elevador: feedback indisponível ou fora da janela de bancada", false);
      return;
    }
    referenceMeters = measuredMeters;
    targetMeters = MathUtil.clamp(meters, 0.0, MAX_TRAVEL_METERS);
  }

  @Override
  public void periodic() {
    io.update();
    double measuredMeters = io.positionMeters();
    boolean ready = canTrackPosition(measuredMeters);
    if (Double.isFinite(targetMeters) && (!DriverStation.isTeleopEnabled() || !ready)) {
      io.stop();
      targetMeters = Double.NaN;
      referenceMeters = Double.NaN;
    } else if (Double.isFinite(targetMeters)) {
      double stepMeters = MAX_REFERENCE_SPEED_MPS * Constants.armConstants.LOOP_PERIOD;
      // Limita o avanço da referência em relação ao carro mesmo se ele travar.
      double next = referenceMeters + MathUtil.clamp(targetMeters - referenceMeters,
          -stepMeters, stepMeters);
      double low = Math.max(0.0, measuredMeters - 0.005);
      double high = Math.min(MAX_TRAVEL_METERS, measuredMeters + 0.005);
      referenceMeters = MathUtil.clamp(next, low, high);
      io.setPositionMeters(referenceMeters);
    }
    SmartDashboard.putBoolean("Elevator/Ready", ready);
    SmartDashboard.putNumber("Elevator/PositionMeters", measuredMeters);
    SmartDashboard.putNumber("Elevator/ReferenceMeters", referenceMeters);
    SmartDashboard.putNumber("Elevator/TargetMeters", targetMeters);
  }
}
