
package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.Constants;

public class Arm extends SubsystemBase {

    private final SparkMax motor = new SparkMax(
            Constants.motorPort,
            com.revrobotics.spark.SparkLowLevel.MotorType.kBrushless);

    private final RelativeEncoder encoder = motor.getEncoder();

    private final SparkClosedLoopController pid = motor.getClosedLoopController();

    private double goalPosition = Constants.startAngleArm;

    public Arm() {

        SparkMaxConfig config = new SparkMaxConfig();

        config
                .inverted(Constants.armInverted)
                .idleMode(IdleMode.kBrake)
                .smartCurrentLimit(Constants.LimitsProtection.maxAmp);

        config.closedLoop
                .p(Constants.ControlParameters.armP)
                .i(Constants.ControlParameters.armI)
                .d(Constants.ControlParameters.armD)
                .outputRange(
                        Constants.LimitsProtection.minPID,
                        Constants.LimitsProtection.maxPID);

        double conversion = (2.0 * Math.PI) /Constants.ControlParameters.armGearRatio;

        config.encoder
                .positionConversionFactor(conversion);

        motor.configure(
                config,
                ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters);

        encoder.setPosition(Constants.startAngleArm);
    }

    public void setReferencePID(double position) {

        goalPosition = MathUtil.clamp(
                position,
                Constants.LimitsProtection.minAngulationArm,
                Constants.LimitsProtection.maxAngulationArm);

        pid.setSetpoint(goalPosition, ControlType.kPosition);
    }

    public double getPosition() {
        return encoder.getPosition();
    }

    public boolean isAtGoal() {
        return Math.abs(goalPosition - getPosition())
                <= Constants.LimitsProtection.Tolerance;
    }
}
