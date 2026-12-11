package frc.robot.subsystems.claw;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public final class Claw extends SubsystemBase {
  public enum Position { OPEN, CLOSED }

  public interface IO {
    default boolean isReady() { return false; }
    default void setPosition(Position position) {}
    default void update() {}
  }

  private final IO io;
  private Position requestedPosition;

  public Claw(IO io) {
    this.io = io;
  }

  public Command moveTo(Position position) {
    return runOnce(() -> {
      if (!io.isReady()) {
        DriverStation.reportWarning("Garra: atuador indisponível", false);
        return;
      }
      io.setPosition(position);
      requestedPosition = position;
    }).withName("Claw" + position);
  }

  @Override
  public void periodic() {
    io.update();
    SmartDashboard.putBoolean("Claw/Ready", io.isReady());
    SmartDashboard.putString("Claw/RequestedPosition",
        requestedPosition == null ? "UNSET" : requestedPosition.name());
  }
}
