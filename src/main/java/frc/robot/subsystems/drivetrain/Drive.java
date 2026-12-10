package frc.robot.subsystems.drivetrain;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import java.util.Optional;
import java.util.Set;
import java.util.function.Supplier;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import static frc.robot.subsystems.drivetrain.DriveConstants.*;
public final class Drive extends SubsystemBase {
    private final DriveIO io;
    private final DriveIO.Inputs inputs = new DriveIO.Inputs();
    private final DriveLocalization localization;
    private final Field2d field = new Field2d();

    public Drive(DriveIO io, Supplier<Optional<LimelightVision.Observation>> vision) {
        this.io = io;
        localization = new DriveLocalization(vision);
        SmartDashboard.putData("Drive/Field", field);
    }

    public Pose2d getPose() { return localization.getPose(); }
    public boolean hasRecentVision(double seconds) { return localization.hasRecentVision(seconds); }
    public Set<Integer> getVisibleTags() { return localization.getVisibleTags(); }
    public boolean hasWheelOdometry() { return inputs.wheelOdometryReady; }
    public boolean isReady() { return inputs.ready; }
    public void arcadeDrive(double forward, double turn, boolean turbo) {
        if (!Double.isFinite(forward) || !Double.isFinite(turn)) { stop(); return; }
        forward = MathUtil.applyDeadband(MathUtil.clamp(forward, -1, 1), DEADBAND) * FORWARD_SIGN;
        turn = MathUtil.applyDeadband(MathUtil.clamp(turn, -1, 1), DEADBAND) * TURN_SIGN * TURN_GAIN;
        double left = forward + turn, right = forward - turn;
        double max = Math.max(1, Math.max(Math.abs(left), Math.abs(right)));
        double scale = turbo ? TURBO_SPEED : NORMAL_SPEED;
        io.setOutputs(left / max * scale, right / max * scale);
        SmartDashboard.putBoolean("Drive/Turbo", turbo);
    }
    public void setAlignmentOutputs(double forward, double turn) {
        io.setOutputs(forward + turn, forward - turn);
        SmartDashboard.putBoolean("Drive/Turbo", false);
    }
    public void stop() { io.stop(); SmartDashboard.putBoolean("Drive/Turbo", false); }
    @Override public void periodic() {
        io.updateInputs(inputs);
        localization.update(inputs);
        field.setRobotPose(getPose());
        SmartDashboard.putBoolean("Drive/RecentAprilTag", hasRecentVision(0.25));
        SmartDashboard.putBoolean("Drive/WheelOdometry", hasWheelOdometry());
        SmartDashboard.putBoolean("Drive/Ready", inputs.ready);
        SmartDashboard.putNumber("Drive/LF", inputs.leftFrontOutput);
        SmartDashboard.putNumber("Drive/LR", inputs.leftRearOutput);
        SmartDashboard.putNumber("Drive/RF", inputs.rightFrontOutput);
        SmartDashboard.putNumber("Drive/RR", inputs.rightRearOutput);
    }
}
