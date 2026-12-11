package frc.robot;

import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

public final class Robot extends TimedRobot {
    private final RobotContainer conjunto = new RobotContainer();

    @Override
    public void robotPeriodic() {
        CommandScheduler.getInstance().run();
    }

    @Override
    public void teleopInit() {
        conjunto.startTeleop();
    }

    @Override
    public void disabledInit() {
        conjunto.stopTeleop();
    }

    @Override
    public void autonomousInit() {
        conjunto.stopTeleop();
    }

    @Override
    public void testInit() {
        conjunto.stopTeleop();
    }
}
