package frc.robot.subsystems.claw;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.subsystems.NeoEndStops;

public final class ClawNeo implements Claw.IO {
  private final NeoEndStops motor;
  private final double moveVolts;
  private final Timer timer = new Timer();
  private Claw.Position target;

  public ClawNeo(NeoEndStops motor, double moveVolts) {
    this.motor = motor;
    this.moveVolts = moveVolts;
  }

  @Override
  public boolean isReady() {
    return motor.ready();
  }

  @Override
  public void setPosition(Claw.Position position) {
    target = position;
    timer.restart();
  }

  @Override
  public void update() {
    if (target == null) {
      return;
    }
    boolean opening = target == Claw.Position.OPEN;
    if (!DriverStation.isTeleopEnabled() || !isReady() || timer.hasElapsed(2.0)
        || (opening ? motor.upperPressed() : motor.lowerPressed())) {
      motor.setVoltage(0.0);
      timer.stop();
      target = null;
      return;
    }
    motor.setVoltage(opening ? moveVolts : -moveVolts);
  }
}
