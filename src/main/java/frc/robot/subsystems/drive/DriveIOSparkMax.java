package frc.robot.subsystems.drive;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.DriveConfig;

public final class DriveIOSparkMax implements DriveIO {
    private final SparkMax liderEsquerdo;
    private final SparkMax liderDireito;
    private final SparkMax seguidorEsquerdo;
    private final SparkMax seguidorDireito;
    private final boolean pronto;

    public DriveIOSparkMax() {
        if (!RobotBase.isReal() || !DriveConfig.canInitializeHardware()) {
            throw new IllegalStateException("Configuração de tração inválida para hardware real");
        }
        liderEsquerdo = new SparkMax(DriveConfig.LIDER_ESQUERDO, MotorType.kBrushed);
        liderDireito = new SparkMax(DriveConfig.LIDER_DIREITO, MotorType.kBrushed);
        seguidorEsquerdo = new SparkMax(DriveConfig.SEGUIDOR_ESQUERDO, MotorType.kBrushed);
        seguidorDireito = new SparkMax(DriveConfig.SEGUIDOR_DIREITO, MotorType.kBrushed);

        stop();
        boolean liderEsquerdoPronto = configure(liderEsquerdo, baseConfig().inverted(DriveConfig.ESQUERDO_INVERTIDO)
            .disableFollowerMode());
        boolean liderDireitoPronto = configure(liderDireito, baseConfig().inverted(DriveConfig.DIREITO_INVERTIDO)
            .disableFollowerMode());
        boolean seguidorEsquerdoPronto = configure(seguidorEsquerdo,
            baseConfig().follow(liderEsquerdo, DriveConfig.SEGUIDOR_ESQUERDO_INVERTE_LIDER));
        boolean seguidorDireitoPronto = configure(seguidorDireito,
            baseConfig().follow(liderDireito, DriveConfig.SEGUIDOR_DIREITO_INVERTE_LIDER));
        pronto = liderEsquerdoPronto && liderDireitoPronto && seguidorEsquerdoPronto && seguidorDireitoPronto;
        stop();
    }

    private static SparkMaxConfig baseConfig() {
        var configuracao = new SparkMaxConfig();
        configuracao.idleMode(IdleMode.kBrake).smartCurrentLimit(DriveConfig.LIMITE_CORRENTE_AMPERES);
        return configuracao;
    }

    private static boolean configure(SparkMax motor, SparkBaseConfig configuracao) {
        REVLibError resultado = motor.configure(configuracao, ResetMode.kResetSafeParameters,
            PersistMode.kNoPersistParameters);
        if (resultado != REVLibError.kOk) {
            DriverStation.reportError("SPARK MAX CAN " + motor.getDeviceId() + ": " + resultado, false);
        }
        return resultado == REVLibError.kOk;
    }

    @Override
    public void setOutputs(double esquerda, double direita) {
        if (!pronto || !DriverStation.isTeleopEnabled()
                || !DriverStation.isJoystickConnected(DriveConfig.PORTA_CONTROLE)) {
            stop();
            return;
        }
        liderEsquerdo.set(esquerda);
        liderDireito.set(direita);
    }

    @Override
    public void stop() {
        liderEsquerdo.stopMotor();
        liderDireito.stopMotor();
        seguidorEsquerdo.stopMotor();
        seguidorDireito.stopMotor();
    }
}
