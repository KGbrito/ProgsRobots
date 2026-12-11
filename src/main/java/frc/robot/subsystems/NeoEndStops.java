package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.DriverStation;

public final class NeoEndStops {
  private final SparkMax motor;
  private final DigitalInput lower;
  private final DigitalInput upper;
  private final boolean pressedValue;
  private final boolean configured;

  public NeoEndStops(int canId, int lowerDio, int upperDio, boolean pressedValue,
      boolean inverted, int currentLimit) {
    motor = new SparkMax(canId, MotorType.kBrushless);
    lower = new DigitalInput(lowerDio);
    upper = new DigitalInput(upperDio);
    this.pressedValue = pressedValue;
    SparkMaxConfig config = new SparkMaxConfig();
    config.inverted(inverted).idleMode(IdleMode.kBrake).smartCurrentLimit(currentLimit);
    configured = motor.configure(config, ResetMode.kResetSafeParameters,
        PersistMode.kNoPersistParameters) == REVLibError.kOk;
  }

  public boolean lowerPressed() { return lower.get() == pressedValue; }
  public boolean upperPressed() { return upper.get() == pressedValue; }

  public boolean ready() {
    return configured && !(lowerPressed() && upperPressed());
  }

  public double rotations() {
    double position = motor.getEncoder().getPosition();
    return motor.getLastError() == REVLibError.kOk ? position : Double.NaN;
  }

  public void setVoltage(double volts) {
    if (!DriverStation.isTeleopEnabled() || !ready() || !Double.isFinite(volts)
        || (volts < 0 && lowerPressed()) || (volts > 0 && upperPressed())) {
      motor.stopMotor();
      return;
    }
    motor.setVoltage(volts);
  }
}
