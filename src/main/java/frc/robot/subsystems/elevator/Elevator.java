package frc.robot.subsystems.elevator;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public final class Elevator extends SubsystemBase {
  public interface IO {
    // O adaptador real só fica pronto após validar feedback, referência e limites.
    default boolean isReady() { return false; }
    default double positionMeters() { return Double.NaN; }
    default void setPositionMeters(double meters) {}
    default void stop() {}
    default void update() {}
  }

  private final IO io;
  private final double levelOneMeters;
  private final double levelTwoMeters;
  private double targetMeters = Double.NaN;

  public Elevator(IO io, double levelOneMeters, double levelTwoMeters) {
    this.io = io;
    this.levelOneMeters = levelOneMeters;
    this.levelTwoMeters = levelTwoMeters;
  }

  public Command levelOne() {
    return runOnce(() -> requestHeight(levelOneMeters)).withName("ElevatorLevelOne");
  }

  public Command levelTwo() {
    return runOnce(() -> requestHeight(levelTwoMeters)).withName("ElevatorLevelTwo");
  }

  private boolean canTrackPosition() {
    return io.isReady() && Double.isFinite(io.positionMeters())
        && Double.isFinite(levelOneMeters) && levelOneMeters >= 0.0
        && Double.isFinite(levelTwoMeters) && levelTwoMeters > levelOneMeters;
  }

  private void requestHeight(double meters) {
    if (!canTrackPosition()) {
      DriverStation.reportWarning("Elevador: referência, feedback ou alturas indisponíveis", false);
      return;
    }
    io.setPositionMeters(meters);
    targetMeters = meters;
  }

  @Override
  public void periodic() {
    io.update();
    boolean ready = canTrackPosition();
    if (Double.isFinite(targetMeters) && (!DriverStation.isTeleopEnabled() || !ready)) {
      io.stop();
      targetMeters = Double.NaN;
    }
    SmartDashboard.putBoolean("Elevator/Ready", ready);
    SmartDashboard.putNumber("Elevator/PositionMeters", io.positionMeters());
    SmartDashboard.putNumber("Elevator/TargetMeters", targetMeters);
  }
}
