package frc.robot;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveIO;
import frc.robot.subsystems.drive.DriveIOSparkMax;

public final class RobotContainer {
    private final Drive tracao = new Drive(createDriveIO());
    private final XboxController xbox = new XboxController(DriveConfig.PORTA_CONTROLE);
    private final Command teleop = new FunctionalCommand(this::resetControls, this::readControls,
        interrompido -> resetControls(), () -> false, tracao);
    private boolean armado;
    private boolean turbo;
    private boolean botaoAAnterior;

    private static DriveIO createDriveIO() {
        if (!RobotBase.isReal()) {
            return new DriveIO() {};
        }
        if (!DriveConfig.canInitializeHardware()) {
            DriverStation.reportWarning("Tração bloqueada: confirme os CAN IDs e as inversões em DriveConfig.", false);
            return new DriveIO() {};
        }
        return new DriveIOSparkMax();
    }

    void startTeleop() {
        resetControls();
        CommandScheduler.getInstance().schedule(teleop);
    }

    void stopTeleop() {
        CommandScheduler.getInstance().cancel(teleop);
        resetControls();
    }

    private void resetControls() {
        armado = false;
        turbo = false;
        botaoAAnterior = false;
        tracao.stop();
    }

    private void readControls() {
        int porta = DriveConfig.PORTA_CONTROLE;
        if (!DriverStation.isTeleopEnabled() || !DriverStation.isJoystickConnected(porta)
                || DriverStation.getStickAxisCount(porta) < 6
                || DriverStation.getStickButtonCount(porta) < 1) {
            resetControls();
            return;
        }

        double avanco = -xbox.getLeftY();
        double giro = xbox.getRightX();
        double eixoXEsquerdo = xbox.getLeftX();
        double eixoYDireito = xbox.getRightY();
        boolean botaoA = xbox.getAButton();
        if (!Double.isFinite(avanco) || !Double.isFinite(giro)
                || !Double.isFinite(eixoXEsquerdo) || !Double.isFinite(eixoYDireito)) {
            resetControls();
            return;
        }
        if (!armado) {
            armado = !botaoA && centered(avanco) && centered(giro) && centered(eixoXEsquerdo) && centered(eixoYDireito);
            tracao.stop();
            return;
        }
        if (botaoA && !botaoAAnterior) {
            turbo = !turbo;
        }
        botaoAAnterior = botaoA;
        tracao.arcadeDrive(avanco, giro, turbo);
    }

    private static boolean centered(double eixo) {
        return Math.abs(eixo) <= DriveConfig.ZONA_MORTA;
    }
}
