package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.Arm;

public class irPara {
    public Command armIrPara(Arm arm, double degrees) {
        return Commands.runOnce(() -> arm.setGoalDegrees(degrees), arm)
            .andThen(Commands.run(arm::applyControl, arm).until(arm::isAtGoal))
            .withName("ArmIrPara" + degrees);

    }
}