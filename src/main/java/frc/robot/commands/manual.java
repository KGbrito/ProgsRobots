package frc.robot.commands;

import java.util.function.DoubleSupplier;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants;
import frc.robot.subsystems.Arm;

public class manual {
    public Command armManual(Arm arm, DoubleSupplier axis) {
    return Commands.run(() -> {
          double deltaRad =
              axis.getAsDouble()
                  * Math.toRadians(Constants.maxManualSpeedPerSecond)
                  * Constants.LOOP_PERIOD;
          arm.setGoalDegrees(Math.toDegrees(arm.getGoalRad() + deltaRad));
          arm.applyControl();
        }, arm)
        .withName("ArmManual");
  }
}
