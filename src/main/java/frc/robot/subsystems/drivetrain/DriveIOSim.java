package frc.robot.subsystems.drivetrain;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.wpilibj.Timer;
import java.util.Optional;
import java.util.Set;

public final class DriveIOSim implements DriveIO {
  public static final int SIM_BAY_ID = 1;
  public static final Pose2d SIM_BAY = new Pose2d(2.0, 2.0, new Rotation2d());
  private static final double PERIOD_SECONDS = 0.02;
  private static final double METERS_PER_SECOND_AT_FULL_OUTPUT = 2.5;
  private Pose2d pose;
  private double left, right, leftDistance, rightDistance;

  public DriveIOSim() {
    this(new Pose2d(3.7, 2.8, Rotation2d.fromDegrees(-145)));
  }

  DriveIOSim(Pose2d initialPose) {
    pose = initialPose;
  }

  public Optional<LimelightVision.Observation> readVision() {
    return Optional.of(new LimelightVision.Observation(
        pose, Timer.getFPGATimestamp(), Set.of(SIM_BAY_ID),
        pose.getTranslation().getDistance(SIM_BAY.getTranslation())));
  }

  @Override
  public void setOutputs(double left, double right) {
    this.left = left;
    this.right = right;
  }

  @Override
  public void updateInputs(Inputs inputs) {
    double dl = left * METERS_PER_SECOND_AT_FULL_OUTPUT * PERIOD_SECONDS;
    double dr = right * METERS_PER_SECOND_AT_FULL_OUTPUT * PERIOD_SECONDS;
    leftDistance += dl;
    rightDistance += dr;
    pose = pose.exp(new Twist2d((dl + dr) / 2.0, 0.0, (dr - dl) / DriveConstants.TRACK_WIDTH_METERS));
    inputs.leftFrontOutput = inputs.leftRearOutput = left;
    inputs.rightFrontOutput = inputs.rightRearOutput = right;
    inputs.leftDistanceMeters = leftDistance;
    inputs.rightDistanceMeters = rightDistance;
    inputs.wheelOdometryReady = true;
    inputs.ready = true;
  }
}
