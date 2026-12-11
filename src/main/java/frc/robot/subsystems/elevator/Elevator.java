package frc.robot.subsystems.elevator;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public final class Elevator extends SubsystemBase {
  public interface IO {
    // O adaptador real só fica pronto após validar feedback, referência e limites.
    default boolean isReady() { return false; }
    default double positionMeters() { return Double.NaN; }
    // Tensão positiva sobe. O adaptador real deve aplicar os fins de curso.
    default void setVoltage(double volts) {}
    default void stop() { setVoltage(0.0); }
    default void update() {}
  }

  // Janela inicial de bancada, medida a partir do zero calibrado do carro.
  private static final double MAX_TRAVEL_METERS = 0.12;
  private static final double LEVEL_ONE_METERS = 0.05;
  private static final double LEVEL_TWO_METERS = 0.10;
  private static final double MAX_REFERENCE_SPEED_MPS = 0.025;

  private static final double MAX_OUTPUT_VOLTS = 1.5;
  private static final double CONTROL_PERIOD_SECONDS = 0.02;

  private final IO io;
  // Ganhos iniciais para a simulação. Calibrar no mecanismo real antes de habilitar.
  private final PIDController positionPid = new PIDController(
      180.0, 0.0, 0.0, CONTROL_PERIOD_SECONDS);
  private double commandedVolts;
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
    positionPid.reset();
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
      positionPid.reset();
      commandedVolts = 0.0;
      targetMeters = Double.NaN;
      referenceMeters = Double.NaN;
    } else if (Double.isFinite(targetMeters)) {
      double stepMeters = MAX_REFERENCE_SPEED_MPS * CONTROL_PERIOD_SECONDS;
      // Limita o avanço da referência em relação ao carro mesmo se ele travar.
      double next = referenceMeters + MathUtil.clamp(targetMeters - referenceMeters,
          -stepMeters, stepMeters);
      double low = Math.max(0.0, measuredMeters - 0.005);
      double high = Math.min(MAX_TRAVEL_METERS, measuredMeters + 0.005);
      referenceMeters = MathUtil.clamp(next, low, high);
      double volts = MathUtil.clamp(positionPid.calculate(measuredMeters, referenceMeters),
          -MAX_OUTPUT_VOLTS, MAX_OUTPUT_VOLTS);
      if ((measuredMeters <= 0.0 && volts < 0.0)
          || (measuredMeters >= MAX_TRAVEL_METERS && volts > 0.0)) {
        volts = 0.0;
        positionPid.reset();
      }
      commandedVolts = volts;
      io.setVoltage(volts);
    }
    SmartDashboard.putBoolean("Elevator/Ready", ready);
    SmartDashboard.putNumber("Elevator/PositionMeters", measuredMeters);
    SmartDashboard.putNumber("Elevator/ReferenceMeters", referenceMeters);
    SmartDashboard.putNumber("Elevator/TargetMeters", targetMeters);
    SmartDashboard.putNumber("Elevator/CommandedVolts", commandedVolts);
  }
}
