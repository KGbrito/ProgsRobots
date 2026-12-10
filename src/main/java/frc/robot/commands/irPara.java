package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Arm;

public class irPara extends Command {

    private Arm arm;
    private double position;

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
    public void execute() {

    }

    @Override
    public void end(boolean interrupted) {

    }
    
    @Override
    public boolean isFinished() {
        return false;
    }
}