package frc.robot.subsystems.drivetrain;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.DoubleArraySubscriber;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.Timer;
import java.util.HashSet;
import java.util.Optional;
import java.util.Set;

public final class LimelightVision {
  public record Observation(Pose2d pose, double timestamp, Set<Integer> tags, double distance) {}

  private final DoubleArraySubscriber poses;
  private long lastFrame;

  public LimelightVision(String tableName) {
    poses = NetworkTableInstance.getDefault().getTable(tableName)
        .getDoubleArrayTopic("botpose_wpiblue").subscribe(new double[0]);
  }

  public Optional<Observation> read() {
    var frame = poses.getAtomic();
    if (frame.timestamp <= lastFrame) {
      return Optional.empty();
    }
    lastFrame = frame.timestamp;
    double[] values = frame.value;
    if (values.length < 11 || !Double.isFinite(values[7])
        || values[7] < 1 || values[7] > (values.length - 11) / 7
        || values[7] != Math.rint(values[7])) {
      return Optional.empty();
    }

    double captureTime = frame.timestamp / 1e6 - values[6] / 1e3;
    double age = Timer.getFPGATimestamp() - captureTime;
    double distance = values[9];
    if (!Double.isFinite(age) || age < 0.0 || age > 0.35
        || !Double.isFinite(values[6]) || values[6] < 0.0
        || !Double.isFinite(values[0]) || !Double.isFinite(values[1])
        || !Double.isFinite(values[2]) || Math.abs(values[2]) > 0.45
        || !Double.isFinite(values[5]) || !Double.isFinite(distance)
        || distance <= 0.0 || distance > 5.0) {
      return Optional.empty();
    }

    Set<Integer> tags = new HashSet<>();
    int count = (int) values[7];
    for (int i = 0; i < count; i++) {
      int offset = 11 + i * 7;
      double id = values[offset];
      double ambiguity = values[offset + 6];
      if (!Double.isFinite(id) || id < 1 || id > Integer.MAX_VALUE || id != Math.rint(id)
          || (count == 1 && (!Double.isFinite(ambiguity)
              || ambiguity < 0.0 || ambiguity > 0.30 || distance > 3.5))) {
        return Optional.empty();
      }
      tags.add((int) id);
    }
    Pose2d pose = new Pose2d(values[0], values[1], Rotation2d.fromDegrees(values[5]));
    return Optional.of(new Observation(pose, captureTime, Set.copyOf(tags), distance));
  }
}
