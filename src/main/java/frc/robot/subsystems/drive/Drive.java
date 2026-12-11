package frc.robot.subsystems.drive;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.DriveConfig;

public final class Drive extends SubsystemBase {
    private final DriveIO interfaceTracao;

    public Drive(DriveIO interfaceTracao) {
        this.interfaceTracao = interfaceTracao;
    }

    public void arcadeDrive(double avanco, double giro, boolean turbo) {
        if (!DriverStation.isTeleopEnabled()
                || !DriverStation.isJoystickConnected(DriveConfig.PORTA_CONTROLE)
                || !Double.isFinite(avanco) || !Double.isFinite(giro)) {
            stop();
            return;
        }
        double avancoAjustado = MathUtil.applyDeadband(MathUtil.clamp(avanco, -1.0, 1.0),
            DriveConfig.ZONA_MORTA) * DriveConfig.SINAL_AVANCO;
        double giroAjustado = MathUtil.applyDeadband(MathUtil.clamp(giro, -1.0, 1.0),
            DriveConfig.ZONA_MORTA) * DriveConfig.SINAL_GIRO;
        double esquerda = avancoAjustado + giroAjustado;
        double direita = avancoAjustado - giroAjustado;
        double fatorNormalizacao = Math.max(1.0, Math.max(Math.abs(esquerda), Math.abs(direita)));
        double limite = turbo ? DriveConfig.LIMITE_TURBO : DriveConfig.LIMITE_NORMAL;
        interfaceTracao.setOutputs(esquerda / fatorNormalizacao * limite, direita / fatorNormalizacao * limite);
    }

    public void stop() {
        interfaceTracao.stop();
    }
}
