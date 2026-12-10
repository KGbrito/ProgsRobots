
package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Arm;

public class irPara extends Command {

    private final Arm arm;
    private final double position;

    public irPara(Arm arm, double position) {

        this.arm = arm;
        this.position = position;

        addRequirements(arm);
    }

    @Override
    public void initialize() {
        arm.setReferencePID(position);
        
    }

    @Override
    public boolean isFinished() {
        return arm.isAtGoal();

    }
}
