package frc.robot.subsystems.drivetrain;
public interface DriveIO {
    class Inputs {
        public double leftFrontOutput, leftRearOutput, rightFrontOutput, rightRearOutput;
        public boolean ready;
        public double leftDistanceMeters, rightDistanceMeters;
        public boolean wheelOdometryReady;
    }
    void updateInputs(Inputs inputs);
    void setOutputs(double left, double right);
    default void stop() { setOutputs(0, 0); }
}
