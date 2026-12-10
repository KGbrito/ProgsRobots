package frc.robot.subsystems.drivetrain;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.estimator.DifferentialDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.DifferentialDriveKinematics;
import edu.wpi.first.wpilibj.Timer;
import java.util.Optional;
import java.util.Set;
import java.util.function.Supplier;

final class DriveLocalization {
  private final Supplier<Optional<LimelightVision.Observation>> vision;
  private DifferentialDrivePoseEstimator estimator;
  private Pose2d pose = new Pose2d();
  private Rotation2d wheelHeading = new Rotation2d();
  private double lastLeft;
  private double lastRight;
  private double lastVisionTime = Double.NEGATIVE_INFINITY;
  private Set<Integer> visibleTags = Set.of();
  private boolean fieldPoseInitialized;

  DriveLocalization(Supplier<Optional<LimelightVision.Observation>> vision) {
    this.vision = vision;
  }

  void update(DriveIO.Inputs inputs) {
    double now = Timer.getFPGATimestamp();
    if (inputs.wheelOdometryReady) {
      updateWheelOdometry(inputs, now);
    } else {
      estimator = null;
    }

    vision.get().ifPresent(observation -> {
      if (observation.timestamp() <= lastVisionTime) {
        return;
      }
      lastVisionTime = observation.timestamp();
      visibleTags = observation.tags();
      if (estimator == null) {
        pose = observation.pose();
      } else if (!fieldPoseInitialized) {
        estimator.resetPosition(wheelHeading, lastLeft, lastRight, observation.pose());
        pose = observation.pose();
      } else {
        double scale = 1.0 + observation.distance() * observation.distance() / 4.0;
        boolean multiTag = observation.tags().size() > 1;
        estimator.addVisionMeasurement(observation.pose(), observation.timestamp(),
            VecBuilder.fill((multiTag ? 0.12 : 0.35) * scale,
                (multiTag ? 0.12 : 0.35) * scale,
                Math.toRadians(multiTag ? 8.0 : 25.0) * scale));
        pose = estimator.getEstimatedPosition();
      }
      fieldPoseInitialized = true;
    });
  }

  private void updateWheelOdometry(DriveIO.Inputs inputs, double now) {
    double left = inputs.leftDistanceMeters;
    double right = inputs.rightDistanceMeters;
    if (estimator == null) {
      estimator = new DifferentialDrivePoseEstimator(
          new DifferentialDriveKinematics(DriveConstants.TRACK_WIDTH_METERS),
          wheelHeading, left, right, pose);
    } else {
      double deltaHeading = ((right - lastRight) - (left - lastLeft))
          / DriveConstants.TRACK_WIDTH_METERS;
      wheelHeading = wheelHeading.plus(Rotation2d.fromRadians(deltaHeading));
    }
    lastLeft = left;
    lastRight = right;
    pose = estimator.updateWithTime(now, wheelHeading, left, right);
  }

  Pose2d getPose() {
    return pose;
  }

  boolean hasRecentVision(double maxAgeSeconds) {
    return fieldPoseInitialized && Timer.getFPGATimestamp() - lastVisionTime <= maxAgeSeconds;
  }

  Set<Integer> getVisibleTags() {
    return visibleTags;
  }
}
