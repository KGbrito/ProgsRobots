package frc.robot.subsystems.drivetrain;
import com.revrobotics.REVLibError;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.ResetMode;
import com.revrobotics.PersistMode;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Encoder;
import java.util.HashSet;
import java.util.Set;
import static frc.robot.subsystems.drivetrain.DriveConstants.*;
public final class DriveIOSparkMax implements DriveIO {
    private final SparkMax lf = new SparkMax(LEFT_FRONT_CAN, MotorType.kBrushed);
    private final SparkMax lr = new SparkMax(LEFT_REAR_CAN, MotorType.kBrushed);
    private final SparkMax rf = new SparkMax(RIGHT_FRONT_CAN, MotorType.kBrushed);
    private final SparkMax rr = new SparkMax(RIGHT_REAR_CAN, MotorType.kBrushed);
    private final boolean ready;
    private Encoder leftEncoder;
    private Encoder rightEncoder;
    public DriveIOSparkMax() {
        ready = configure(lf, LEFT_FRONT_INVERTED) & configure(lr, LEFT_REAR_INVERTED)
              & configure(rf, RIGHT_FRONT_INVERTED) & configure(rr, RIGHT_REAR_INVERTED);
        configureWheelEncoders();
        stop();
    }
    private void configureWheelEncoders() {
        int[] channels = {LEFT_ENCODER_A, LEFT_ENCODER_B, RIGHT_ENCODER_A, RIGHT_ENCODER_B};
        Set<Integer> used = new HashSet<>();
        for (int channel : channels) {
            if (channel < 0) {
                return;
            }
            if (channel >= 26 || !used.add(channel)) {
                DriverStation.reportError("Drive: canal DIO inválido ou repetido", false);
                return;
            }
        }
        if (!Double.isFinite(LEFT_METERS_PER_PULSE) || LEFT_METERS_PER_PULSE <= 0.0
                || !Double.isFinite(RIGHT_METERS_PER_PULSE) || RIGHT_METERS_PER_PULSE <= 0.0) {
            return;
        }
        leftEncoder = new Encoder(LEFT_ENCODER_A, LEFT_ENCODER_B, LEFT_ENCODER_REVERSED);
        rightEncoder = new Encoder(RIGHT_ENCODER_A, RIGHT_ENCODER_B, RIGHT_ENCODER_REVERSED);
        leftEncoder.setDistancePerPulse(LEFT_METERS_PER_PULSE);
        rightEncoder.setDistancePerPulse(RIGHT_METERS_PER_PULSE);
    }

    private boolean configure(SparkMax motor, boolean inverted) {
        SparkMaxConfig config = new SparkMaxConfig();
        config.inverted(inverted).idleMode(IdleMode.kBrake).smartCurrentLimit(CURRENT_LIMIT).disableFollowerMode();
        REVLibError result = motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);
        if (result != REVLibError.kOk) DriverStation.reportError("Drive CAN " + motor.getDeviceId() + ": " + result, false);
        return result == REVLibError.kOk;
    }
    public void updateInputs(Inputs i) {
        i.wheelOdometryReady = leftEncoder != null && rightEncoder != null;
        if (i.wheelOdometryReady) {
            i.leftDistanceMeters = leftEncoder.getDistance();
            i.rightDistanceMeters = rightEncoder.getDistance();
        }
        i.leftFrontOutput = lf.getAppliedOutput(); i.leftRearOutput = lr.getAppliedOutput();
        i.rightFrontOutput = rf.getAppliedOutput(); i.rightRearOutput = rr.getAppliedOutput(); i.ready = ready;
    }
    public void setOutputs(double left, double right) {
        if (!ready || DriverStation.isDisabled()) { left = 0; right = 0; }
        lf.set(left); lr.set(left); rf.set(right); rr.set(right);
    }
}
