package frc.robot.subsystems.intake;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.Intake.RollerSettings;

public class Roller extends SubsystemBase {
  private final SparkMax motor;
  private final RelativeEncoder encoder;
  private final SparkClosedLoopController closedLoop;
  private final boolean ready;
  private final double configuredRpm;
  private double targetRpm;

  public Roller(String name, RollerSettings settings) {
    setName(name);
    motor = new SparkMax(settings.canId(), MotorType.kBrushless);
    configuredRpm = settings.targetRpm();

    SparkMaxConfig config = new SparkMaxConfig();
    config.inverted(settings.inverted())
        .idleMode(IdleMode.kCoast)
        .smartCurrentLimit(settings.currentLimitAmps());
    config.closedLoop.pid(settings.kP(), settings.kI(), settings.kD()).outputRange(-0.4, 0.4);
    config.closedLoop.feedForward.kV(settings.kV());

    REVLibError result = motor.configure(
        config, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);
    encoder = motor.getEncoder();
    closedLoop = motor.getClosedLoopController();
    ready = result == REVLibError.kOk && configuredRpm != 0.0
        && (settings.kP() > 0.0 || settings.kV() > 0.0);

    if (result != REVLibError.kOk) {
      DriverStation.reportError(name + ": falha ao configurar SPARK MAX (" + result + ")", false);
    }
  }

  public Command runAtTargetSpeed() {
    return runEnd(this::applyTargetSpeed, this::stop).withName(getName() + "Velocity");
  }

  private void applyTargetSpeed() {
    if (!ready || closedLoop.setSetpoint(configuredRpm, ControlType.kVelocity) != REVLibError.kOk) {
      stop();
      return;
    }
    targetRpm = configuredRpm;
  }

  private void stop() {
    targetRpm = 0.0;
    motor.stopMotor();
  }

  @Override
  public void periodic() {
    SmartDashboard.putBoolean(getName() + "/Pronto", ready);
    SmartDashboard.putNumber(getName() + "/RPMAlvo", targetRpm);
    SmartDashboard.putNumber(getName() + "/RPMMedido", encoder.getVelocity());
    SmartDashboard.putNumber(getName() + "/SaidaAplicada", motor.getAppliedOutput());
  }
}
