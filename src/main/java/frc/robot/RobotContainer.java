// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.commands.BayAlignment;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.NeoEndStops;
import frc.robot.subsystems.claw.Claw;
import frc.robot.subsystems.claw.ClawNeo;
import frc.robot.subsystems.drivetrain.Drive;
import frc.robot.subsystems.drivetrain.DriveConstants;
import frc.robot.subsystems.drivetrain.DriveIOSim;
import frc.robot.subsystems.drivetrain.DriveIOSparkMax;
import frc.robot.subsystems.drivetrain.LimelightVision;
import frc.robot.subsystems.drivetrain.VisionConstants;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorNeo;
import frc.robot.subsystems.elevator.ElevatorSim;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.Roller;

import java.util.HashSet;
import java.util.Optional;
import java.util.Set;
import java.util.function.IntFunction;
import java.util.function.Supplier;

/** Cria os subsistemas, liga os botões e escolhe o autônomo. */
public class RobotContainer {

  private final Arm arm = createArm();

  private final CommandXboxController controller = new CommandXboxController(Constants.armConstants.ControllerPort);

  public RobotContainer() {
    configureBindings();
    configureClawAndElevatorBindings();
    configureRollerBindings();
    configureDrive();
  }

  private Arm createArm() {
    int id = Constants.armConstants.motorPort;
    if (id < 0) {
      return null;
    }
    if (id > 62) {
      DriverStation.reportError("Braço: CAN ID inválido: " + id, false);
      return null;
    }
    return new Arm();
  }

  private void configureBindings() {
    if (arm != null) {
      controller.y().and(DriverStation::isTeleopEnabled)
          .onTrue(arm.irPara(Constants.LimitsProtection.maxAngulationArm));
    }
  }

  private void configureClawAndElevatorBindings() {
    boolean simulation = RobotBase.isSimulation();
    Claw.IO clawIO = simulation ? new Claw.IO() {
      @Override
      public boolean isReady() {
        return true;
      }
    } : createClawIO();
    Claw claw = new Claw(clawIO);

    Elevator elevator = simulation
        ? new Elevator(new ElevatorSim())
        : new Elevator(createElevatorIO());

    Trigger teleop = new Trigger(DriverStation::isTeleopEnabled);
    Trigger openClaw = controller.rightTrigger();
    controller.leftTrigger().and(openClaw.negate()).and(teleop)
        .onTrue(claw.moveTo(Claw.Position.CLOSED));
    openClaw.and(teleop).onTrue(claw.moveTo(Claw.Position.OPEN));
    controller.a().and(teleop).onTrue(elevator.levelOne());
    controller.x().and(teleop).onTrue(elevator.levelTwo());
  }

  private Claw.IO createClawIO() {
    double volts = Constants.CLAW_MOVE_VOLTS;
    if (Double.isFinite(volts) && volts > 0.0 && volts <= 3.0
        && endStopsConfigured(Constants.CLAW_NEO, Constants.ELEVATOR_NEO)) {
      return new ClawNeo(createNeoEndStops(Constants.CLAW_NEO), volts);
    }
    return new Claw.IO() {};
  }

  private Elevator.IO createElevatorIO() {
    double scale = Constants.ELEVATOR_METERS_PER_MOTOR_TURN;
    if (Double.isFinite(scale) && scale > 0.0
        && endStopsConfigured(Constants.ELEVATOR_NEO, Constants.CLAW_NEO)) {
      return new ElevatorNeo(createNeoEndStops(Constants.ELEVATOR_NEO), scale);
    }
    return new Elevator.IO() {};
  }

  private boolean endStopsConfigured(Constants.NeoMechanism mechanism, Constants.NeoMechanism other) {
    int can = mechanism.can();
    int low = mechanism.lowerDio();
    int high = mechanism.upperDio();
    return can >= 0 && can <= 62 && can != other.can() && can != Constants.armConstants.motorPort
        && can != Constants.Intake.INTAKE.canId() && can != Constants.Intake.INDEXER.canId()
        && can != DriveConstants.LEFT_FRONT_CAN && can != DriveConstants.LEFT_REAR_CAN
        && can != DriveConstants.RIGHT_FRONT_CAN && can != DriveConstants.RIGHT_REAR_CAN
        && low != high && dioAvailable(low, other) && dioAvailable(high, other);
  }

  private boolean dioAvailable(int channel, Constants.NeoMechanism other) {
    return channel >= 0 && channel < 26 && channel != other.lowerDio() && channel != other.upperDio()
        && channel != DriveConstants.LEFT_ENCODER_A && channel != DriveConstants.LEFT_ENCODER_B
        && channel != DriveConstants.RIGHT_ENCODER_A && channel != DriveConstants.RIGHT_ENCODER_B;
  }

  private NeoEndStops createNeoEndStops(Constants.NeoMechanism mechanism) {
    return new NeoEndStops(mechanism.can(), mechanism.lowerDio(), mechanism.upperDio(),
        mechanism.pressedValue(), mechanism.inverted(), mechanism.currentLimit());
  }

  private void configureDrive() {
    Drive drive;
    IntFunction<Optional<Pose2d>> tagPose;
    int[] bayIds;
    double standoffMeters;
    if (RobotBase.isSimulation()) {
      DriveIOSim sim = new DriveIOSim();
      drive = new Drive(sim, sim::readVision);
      tagPose = id -> id == DriveIOSim.SIM_BAY_ID
          ? Optional.of(DriveIOSim.SIM_BAY)
          : Optional.empty();
      bayIds = new int[] { DriveIOSim.SIM_BAY_ID };
      standoffMeters = 0.50;
    } else {
      if (!driveCanIdsAreValid()) {
        return;
      }
      LimelightVision limelight = new LimelightVision(VisionConstants.LIMELIGHT_NAME);
      drive = new Drive(new DriveIOSparkMax(), limelight::read);
      AprilTagFieldLayout layout = AprilTagFieldLayout.loadField(VisionConstants.FIELD);
      tagPose = id -> layout.getTagPose(id).map(pose -> pose.toPose2d());
      bayIds = VisionConstants.BAY_TAG_IDS;
      standoffMeters = VisionConstants.BAY_STANDOFF_METERS;
    }

    controller.povUp().and(DriverStation::isTeleopEnabled)
        .whileTrue(new BayAlignment(drive, tagPose, bayIds, standoffMeters,
            VisionConstants.BAY_APPROACH_EXTRA_METERS).withTimeout(8.0));

    drive.setDefaultCommand(drive.runEnd(() -> {
      if (DriverStation.isTeleopEnabled()) {
        drive.arcadeDrive(-controller.getLeftY(), controller.getRightX(), controller.b().getAsBoolean());
      } else {
        drive.stop();
      }
    }, drive::stop).withName("DriveTeleop"));
  }

  private boolean driveCanIdsAreValid() {
    Set<Integer> reservedIds = new HashSet<>();
    reservedIds.add(Constants.armConstants.motorPort);
    reservedIds.add(Constants.Intake.INTAKE.canId());
    reservedIds.add(Constants.Intake.INDEXER.canId());
    reservedIds.add(Constants.CLAW_NEO.can());
    reservedIds.add(Constants.ELEVATOR_NEO.can());
    int[] driveIds = {
        DriveConstants.LEFT_FRONT_CAN, DriveConstants.LEFT_REAR_CAN,
        DriveConstants.RIGHT_FRONT_CAN, DriveConstants.RIGHT_REAR_CAN
    };
    for (int id : driveIds) {
      if (id < 0) {
        return false;
      }
    }
    for (int id : driveIds) {
      if (id > 62 || !reservedIds.add(id)) {
        DriverStation.reportError("Drive: CAN ID inválido ou já reservado: " + id, false);
        return false;
      }
    }
    return true;
  }

  private void configureRollerBindings() {
    int intakeId = Constants.Intake.INTAKE.canId();
    int indexerId = Constants.Intake.INDEXER.canId();

    if (intakeId >= 0 && intakeId == indexerId) {
      DriverStation.reportError("Intake e Indexer têm o mesmo CAN ID", false);
      return;
    }

    bindRoller("Intake", Constants.Intake.INTAKE, controller.rightBumper(), Intake::new);
    bindRoller("Indexer", Constants.Intake.INDEXER, controller.leftBumper(), Indexer::new);
  }

  private void bindRoller(
      String name, Constants.Intake.RollerSettings settings, Trigger button,
      Supplier<Roller> createRoller) {
    if (settings.canId() < 0) {
      return;
    }
    if (settings.canId() > 62 || settings.canId() == Constants.armConstants.motorPort) {
      DriverStation.reportError(name + ": CAN ID inválido ou já usado pelo braço", false);
      return;
    }

    Roller roller = createRoller.get();
    button.and(DriverStation::isTeleopEnabled).whileTrue(roller.runAtTargetSpeed());
  }

  public Command getAutonomousCommand() {
    if (arm == null) {
      return Commands.none();
    }
    // Sobe, espera 1 segundo e desce.
    return Commands.sequence(
        arm.irPara(Constants.LimitsProtection.maxAngulationArm),
        Commands.waitSeconds(1.0),
        arm.irPara(Constants.LimitsProtection.minAngulationArm))
        .withName("AutoBraco");
  }
}
