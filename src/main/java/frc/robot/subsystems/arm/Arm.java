package frc.robot.subsystems.arm;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants;

public class Arm extends SubsystemBase {

    private final SparkMax motor = new SparkMax(Constants.armConstants.motorPort,com.revrobotics.spark.SparkLowLevel.MotorType.kBrushless);

    private final RelativeEncoder encoder = motor.getEncoder();

    private final SparkClosedLoopController closedLoop = motor.getClosedLoopController();

    private final ArmFeedforward aFF = new ArmFeedforward(Constants.ControlParameters.armKs, Constants.ControlParameters.armKg, 0.0);

    private double goalRad = Constants.armConstants.startAngleArm;

    public final Trigger atGoal = new Trigger(this::isAtGoal);

    public Arm() {

        SparkMaxConfig config = new SparkMaxConfig();

        config
                .inverted(Constants.armConstants.armInverted)
                .idleMode(IdleMode.kBrake)
                .smartCurrentLimit(Constants.LimitsProtection.maxAmp);

        config.closedLoop
                .p(Constants.ControlParameters.armP)
                .i(Constants.ControlParameters.armI)
                .d(Constants.ControlParameters.armD)
                .outputRange(Constants.LimitsProtection.minPID, Constants.LimitsProtection.maxPID);

        double radiansPerMotorRotation = (2.0 * Math.PI) / Constants.ControlParameters.armGearRatio;

        config.encoder
                .positionConversionFactor(radiansPerMotorRotation)
                .velocityConversionFactor(radiansPerMotorRotation / 60.0);

        motor.configure(
                config,
                ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters);

        encoder.setPosition(Constants.armConstants.startAngleArm);
    }

    public boolean isAtGoal() {

        double error = Math.abs(goalRad - encoder.getPosition());

        return error <= Constants.LimitsProtection.Tolerance;
    }

    public double getPositionRad() {
        return encoder.getPosition();
    }

    public void setGoalRad(double positionRad) {

        goalRad = MathUtil.clamp(
                positionRad,
                Constants.LimitsProtection.minAngulationArm,
                Constants.LimitsProtection.maxAngulationArm);
    }

    public void applyControl() {

        double measuredRad = encoder.getPosition();

        double gravityVolts = aFF.calculate(measuredRad, 0.0);

        closedLoop.setSetpoint(
                goalRad,
                ControlType.kPosition,
                ClosedLoopSlot.kSlot0,
                gravityVolts);
    }
    
    public void setReferencePID(double position) {
        setGoalRad(position);
        applyControl();
    }

    public void stop() {
        motor.stopMotor();
    }

    public Command irPara(double positionRad) {
        return runOnce(() -> setReferencePID(positionRad))
                .andThen(run(this::applyControl).until(this::isAtGoal))
                .finallyDo(interrupted -> {
                    if (interrupted) {
                        stop();
                    }
                })
                .withName("ArmIrPara");
    }

    @Override
    public void periodic() {

        if (DriverStation.isDisabled()) {
            stop();
            goalRad = encoder.getPosition();
        }

        SmartDashboard.putNumber(
                "Arm/PosicaoRad",
                getPositionRad());

        SmartDashboard.putNumber(
                "Arm/AlvoRad",
                goalRad);

        SmartDashboard.putBoolean(
                "Arm/NoAlvo",
                isAtGoal());
    }

    public double getGoalRad() {
        return goalRad;
    }
}
