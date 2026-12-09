package frc.robot.subsystems;

import com.revrobotics.RelativeEncoder;
import java.util.function.DoubleSupplier;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants;

public class Arm extends SubsystemBase {

    private final double armP = Constants.armDefaultKp;
    private final double armD = Constants.armDefaultKd;

    private final PIDController pid = new PIDController(armP, 0, armD);

    private final SparkMax motor = new SparkMax(Constants.motorPort, MotorType.kBrushless);
    private final RelativeEncoder encoder = motor.getEncoder();

    private final ArmFeedforward aFF = new ArmFeedforward(Constants.armKs, Constants.armKg, 0.0);

    private double goalRad = Math.toRadians(Constants.startAngle);

    public final Trigger atGoal = new Trigger(this::isAtGoal);

    public Arm() {
        SparkMaxConfig config = new SparkMaxConfig();
        config
                .inverted(Constants.armInverted)
                .idleMode(IdleMode.kBrake)
                .smartCurrentLimit(Constants.maxAmp);

        double radiansPerMotorRotation = 2.0 / Math.PI * Constants.armGearRatio;

        config.encoder
                .positionConversionFactor(radiansPerMotorRotation)
                .velocityConversionFactor(radiansPerMotorRotation / 60.0);

        motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        encoder.setPosition(Math.toRadians(Constants.startAngle));
        pid.setTolerance(Math.toRadians(Constants.ToleranceDegrees));

    }

    public boolean isAtGoal() {
        return Math.toDegrees(encoder.getPosition() - goalRad) < Math.toRadians(Constants.ToleranceDegrees);
    }

    public double getAngleDegrees() {
        return Math.toDegrees(encoder.getPosition());
    }

    public void setGoalDegrees(double degrees) {
        double clamped = MathUtil.clamp(degrees, Constants.minAngulationArm, Constants.maxAngulationArm);
        goalRad = Math.toRadians(clamped);
    }

    public void applyControl() {
        double measuredRad = encoder.getPosition();
        double pidVolts = pid.calculate(measuredRad, goalRad);
        double gravityVolts = aFF.calculate(measuredRad, 0.0);
        double volts = MathUtil.clamp(pidVolts + gravityVolts, -Constants.maxVolts, Constants.maxVolts);
        motor.setVoltage(volts);
    }

    public Command manual(DoubleSupplier axis) {
        return run(() -> {
            double deltaRad = axis.getAsDouble()
                    * Math.toRadians(Constants.maxManualSpeedPerSecond)
                    * Constants.LOOP_PERIOD;
            setGoalDegrees(Math.toDegrees(goalRad + deltaRad));
            applyControl();
        })
                .withName("ArmManual");
    }

    /**
     * Vai até um ângulo (em graus) e termina quando chega. Depois o comando padrão
     * assume.
     */
    public Command irPara(double degrees) {
        return runOnce(() -> setGoalDegrees(degrees))
                .andThen(run(this::applyControl).until(this::isAtGoal))
                .withName("ArmIrPara" + degrees);
    }


    @Override
    public void periodic() {
        if (DriverStation.isDisabled()) {
            goalRad = encoder.getPosition();
        }

        SmartDashboard.putNumber("Arm/AnguloGraus", getAngleDegrees());
        SmartDashboard.putNumber("Arm/AlvoGraus", Math.toDegrees(goalRad));
        SmartDashboard.putBoolean("Arm/NoAlvo", isAtGoal());

    }
    public double getGoalRad() {
        return goalRad;
    }
}
