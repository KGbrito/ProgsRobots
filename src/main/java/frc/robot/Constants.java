// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide
 * numerical or boolean
 * constants. This class should not be used for any other purpose. All constants
 * should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>
 * It is advised to statically import this class (or one of its inner classes)
 * wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {

  // Um SPARK MAX brushless com encoder integrado por mecanismo.
  // Preencha o CAN ID, o alvo em RPM do motor e os ganhos de cada mecanismo.
  public static final class Intake {
  public record RollerSettings(
      int canId, boolean inverted, int currentLimitAmps, double targetRpm,
      double kP, double kI, double kD, double kV) {}

  public static final RollerSettings INTAKE = new RollerSettings(-1, false, 20, 0.0, 0.0, 0.0, 0.0, 0.0);
  public static final RollerSettings INDEXER = new RollerSettings(-1, false, 20, 0.0, 0.0, 0.0, 0.0, 0.0);

}

  public static final class armConstants{
  public static final int ControllerPort = 0;
  public static final int motorPort = -1; // TODO: CAN do braço após refazer a elétrica.
  public static final double startAngleArm = 0.0;
  public static final boolean armInverted = true;
  public static final double LOOP_PERIOD = .02;

}
  public static final class ControlParameters {
    public static final double armP = 0.5;
    public static final double armI = 0.0;
    public static final double armD = 0.0;
    public static final double armKg = 0.0;
    public static final double armKs = 0.0;
    public static final double armGearRatio = 25.0;
  }

  public static final class LimitsProtection {
    public static final double minAngulationArm = 0.0;
    public static final double maxAngulationArm = Math.toRadians(90.0);
    public static final double actualPositionTEST = 0.0;
    public static final double maxManualSpeedPerSecond = 0.30;
    public static final double minManualSpeed = -0.30;
    public static final int maxAmp = 80;
    public static final double maxVolts = 0.8;
    public static final double maxPID = 0.4;
    public static final double minPID = -0.4;
    public static final double Tolerance = Math.toRadians(2.0);
  }


  public record NeoMechanism(int can, int lowerDio, int upperDio,
      boolean pressedValue, boolean inverted, int currentLimit) {}

  // Para o elevador, inferior = zero; para a garra, inferior = fechada.
  public static final NeoMechanism ELEVATOR_NEO = new NeoMechanism(-1, -1, -1, false, false, 20);
  public static final NeoMechanism CLAW_NEO = new NeoMechanism(-1, -1, -1, false, false, 20);
  public static final double ELEVATOR_METERS_PER_MOTOR_TURN = Double.NaN;
  public static final double CLAW_MOVE_VOLTS = Double.NaN;
}
