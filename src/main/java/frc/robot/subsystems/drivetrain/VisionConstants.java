package frc.robot.subsystems.drivetrain;

import edu.wpi.first.apriltag.AprilTagFields;

public final class VisionConstants {
  private VisionConstants() {}

  public static final String LIMELIGHT_NAME = "limelight";
  // Use o mesmo mapa no dashboard da câmera. Troque para AndyMark se necessário.
  public static final AprilTagFields FIELD = AprilTagFields.k2026RebuiltWelded;
  // IDs das tags das baias permitidas e distâncias medidas a partir do centro do robô.
  public static final int[] BAY_TAG_IDS = {};
  public static final double BAY_STANDOFF_METERS = Double.NaN;
  public static final double BAY_APPROACH_EXTRA_METERS = 0.65;
}
