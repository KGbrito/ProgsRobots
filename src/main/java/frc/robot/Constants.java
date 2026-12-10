// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
    // ID das portas do sistema
  public static final int ControllerPort = 0;
  public static final int motorPort = 11; // TODO: Mudar para o id certo

  public static final class ControlParameters{
    // Padrão das variaveis que vão ser usadas
  public static final double armP = .5;
  public static final double armI = 0;
  public static final double armD = 0.0;

  public static final double armKg = 0.0;
  public static final double armKs = 0.0;

  public static final double armGearRatio = 25;

}
public static final class LimitsProtection {
    // Proteção para nao passar do limite
  public static final double minAngulationArm = 0.0;
  public static final double maxAngulationArm = Math.PI / 2.0;
  
  public static final double maxManualSpeedPerSecond = .30;
  public static final double minManualSpeed = -.30;
  
  public static final int maxAmp = 80;
  public static final double maxVolts = .8;
  
  public static final double maxPID = .4;
  public static final double minPID = -.4;

  public static final double Tolerance = .05;
}

    // Constantes diversas
  public static final double startAngleArm = 0.0;
  public static final boolean armInverted = true;
  public static final double LOOP_PERIOD = .02;

}