// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.Arm;

/** Cria os subsistemas, liga os botões e escolhe o autônomo. */
public class RobotContainer {

  private final Arm arm = new Arm();

  // Se for controle de Xbox, troque por CommandXboxController (a() e b() no lugar de cross() e circle()).
  private final CommandXboxController controller = new CommandXboxController(Constants.ControllerPort);

  public RobotContainer() {
    configureBindings();
  }

  private void configureBindings() {
    // Enquanto nenhum outro comando usar o braço: joystick esquerdo move o alvo.
    arm.setDefaultCommand(
        arm.manual(() -> MathUtil.applyDeadband(-controller.getLeftY(), 0.1)));

    // X sobe até o limite máximo, O desce até o mínimo.
    controller.a().onTrue(arm.irPara(Constants.maxAngulationArm));
    controller.b().onTrue(arm.irPara(Constants.minAngulationArm));
  }

  public Command getAutonomousCommand() {
    // Sobe, espera 1 segundo e desce.
    return Commands.sequence(
            arm.irPara(Constants.maxAngulationArm),
            Commands.waitSeconds(1.0),
            arm.irPara(Constants.minAngulationArm))
        .withName("AutoBraco");
  }
}