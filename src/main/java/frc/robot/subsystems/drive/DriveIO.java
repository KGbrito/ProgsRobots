package frc.robot.subsystems.drive;

public interface DriveIO {
    default void setOutputs(double esquerda, double direita) {}

    default void stop() {
        setOutputs(0.0, 0.0);
    }
}
