package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.drivetrain.Drive;
import java.util.Optional;
import java.util.function.IntFunction;

public final class BayAlignment extends Command {
  private enum Phase { STAGING, FACE_BAY, APPROACH }

  private static final double POSITION_TOLERANCE_METERS = 0.08;
  private static final double ANGLE_TOLERANCE_DEGREES = 3.0;
  private static final double MAX_TURN_OUTPUT = 0.32;

  private final Drive drive;
  private final IntFunction<Optional<Pose2d>> tagPose;
  private final int[] allowedIds;
  private final double standoff;
  private final double stagingDistance;
  private Pose2d face;
  private Phase phase;
  private boolean finished;

  public BayAlignment(Drive drive, IntFunction<Optional<Pose2d>> tagPose, int[] allowedIds,
      double standoff, double approachExtra) {
    this.drive = drive;
    this.tagPose = tagPose;
    this.allowedIds = allowedIds.clone();
    this.standoff = standoff;
    stagingDistance = standoff + approachExtra;
    addRequirements(drive);
  }

  @Override
  public void initialize() {
    finished = false;
    face = null;
    drive.stop();
    SmartDashboard.putNumber("Bay/TagId", -1);
    if (!Double.isFinite(standoff) || standoff <= 0.0 || !drive.hasRecentVision(0.25)) {
      finish("WaitingForVisionOrConfiguration");
      return;
    }

    Pose2d robot = drive.getPose();
    double bestDistance = Double.POSITIVE_INFINITY;
    int selectedId = -1;
    for (int id : allowedIds) {
      if (!drive.getVisibleTags().contains(id)) {
        continue;
      }
      Optional<Pose2d> candidate = tagPose.apply(id);
      if (candidate.isEmpty() || robot.relativeTo(candidate.get()).getX() < standoff - 0.10) {
        continue;
      }
      double distance = robot.getTranslation().getDistance(candidate.get().getTranslation());
      if (distance < bestDistance) {
        face = candidate.get();
        bestDistance = distance;
        selectedId = id;
      }
    }
    if (face == null) {
      finish("NoVisibleBayInFront");
      return;
    }

    SmartDashboard.putNumber("Bay/TagId", selectedId);
    Pose2d relative = robot.relativeTo(face);
    phase = Math.abs(relative.getY()) <= POSITION_TOLERANCE_METERS
        ? Phase.FACE_BAY : Phase.STAGING;
  }

  @Override
  public void execute() {
    if (finished) {
      return;
    }
    if (!DriverStation.isTeleopEnabled() || !drive.isReady()
        || !drive.hasRecentVision(drive.hasWheelOdometry() ? 0.9 : 0.25)) {
      finish("LostLocalization");
      return;
    }
    Pose2d relative = drive.getPose().relativeTo(face);
    double x = relative.getX();
    double y = relative.getY();
    double faceError = Rotation2d.kPi.minus(relative.getRotation()).getDegrees();

    SmartDashboard.putString("Bay/Status", phase.name());
    SmartDashboard.putNumber("Bay/DistanceNormalMeters", x);
    SmartDashboard.putNumber("Bay/LateralErrorMeters", y);
    SmartDashboard.putNumber("Bay/HeadingErrorDegrees", faceError);

    if (x < standoff - 0.10) {
      finish("TooClose");
      return;
    }

    switch (phase) {
      case STAGING -> {
        Translation2d delta = new Translation2d(stagingDistance - x, -y);
        if (delta.getNorm() <= POSITION_TOLERANCE_METERS) {
          phase = Phase.FACE_BAY;
          drive.stop();
        } else {
          double headingError = delta.getAngle().minus(relative.getRotation()).getDegrees();
          // Se o ponto estiver atrás, recua devagar em vez de virar as costas à câmera.
          boolean reverse = Math.abs(headingError) > 90.0;
          double error = reverse ? MathUtil.inputModulus(headingError - 180, -180, 180)
              : headingError;
          double speed = Math.abs(error) > 12.0 ? 0.0 : MathUtil.clamp(delta.getNorm() * 0.8, 0.10, 0.28);
          drive.setAlignmentOutputs(reverse ? -speed : speed, turnFor(error));
        }
      }
      case FACE_BAY -> {
        if (Math.abs(faceError) <= ANGLE_TOLERANCE_DEGREES) {
          phase = Phase.APPROACH;
          drive.stop();
        } else {
          drive.setAlignmentOutputs(0.0, turnFor(faceError));
        }
      }
      case APPROACH -> {
        if (x - standoff <= POSITION_TOLERANCE_METERS) {
          if (Math.abs(y) > POSITION_TOLERANCE_METERS) {
            finish("OutsideBayCenterline");
          } else if (Math.abs(faceError) <= ANGLE_TOLERANCE_DEGREES) {
            finish("Aligned");
          } else {
            drive.setAlignmentOutputs(0.0, turnFor(faceError));
          }
          return;
        }

        // Corrige o erro lateral ao avançar sem apontar de lado para a abertura.
        double correction = MathUtil.clamp(Math.toDegrees(Math.atan2(y, Math.max(0.30, x - standoff))),
            -18.0, 18.0);
        double error = MathUtil.inputModulus(faceError + correction, -180.0, 180.0);
        double speed = Math.abs(error) > 14.0 ? 0.0
            : MathUtil.clamp((x - standoff) * 0.75, 0.10, 0.28);
        drive.setAlignmentOutputs(speed, turnFor(error));
      }
    }
  }

  private double turnFor(double errorDegrees) {
    if (Math.abs(errorDegrees) <= ANGLE_TOLERANCE_DEGREES) {
      return 0.0;
    }
    // WPILib usa giro positivo anti-horário. A mistura arcade usa direita positiva.
    return -Math.copySign(MathUtil.clamp(Math.abs(errorDegrees) * 0.018, 0.10, MAX_TURN_OUTPUT),
        errorDegrees);
  }

  private void finish(String status) {
    finished = true;
    drive.stop();
    SmartDashboard.putString("Bay/Status", status);
  }

  @Override
  public boolean isFinished() {
    return finished;
  }

  @Override
  public void end(boolean interrupted) {
    drive.stop();
    if (interrupted) {
      SmartDashboard.putString("Bay/Status", "Stopped");
    }
  }
}
