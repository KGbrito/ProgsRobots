package frc.robot.subsystems.drivetrain;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import frc.robot.commands.BayAlignment;
import java.util.Optional;
import java.util.concurrent.atomic.AtomicBoolean;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;
import org.junit.jupiter.api.Test;

class BayAlignmentTest {
  @BeforeEach
  void enableTeleop() {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAutonomous(false);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
  }

  @AfterEach
  void disableTeleop() {
    DriverStationSim.resetData();
    DriverStationSim.notifyNewData();
    SimHooks.resumeTiming();
  }

  @ParameterizedTest
  @ValueSource(doubles = {-0.8, 0.8})
  void approachesSquarelyFromEitherDiagonal(double lateralOffset) {
    DriveIOSim io = new DriveIOSim(new Pose2d(3.7, 2.0 + lateralOffset,
        Rotation2d.fromDegrees(lateralOffset > 0 ? -145 : 145)));
    Drive drive = new Drive(io, io::readVision);
    BayAlignment command = commandFor(drive);
    drive.periodic();
    command.initialize();
    for (int i = 0; i < 400 && !command.isFinished(); i++) {
      step(drive, command);
    }
    assertTrue(command.isFinished(), "Alignment should finish within eight seconds");
    command.end(false);
    Pose2d pose = drive.getPose().relativeTo(DriveIOSim.SIM_BAY);
    assertEquals(0.50, pose.getX(), 0.09);
    assertEquals(0.0, pose.getY(), 0.08);
    assertEquals(0.0, pose.getRotation().minus(Rotation2d.kPi).getDegrees(), 3.1);
  }

  @Test
  void stopsWhenVisionIsLost() {
    DriveIOSim io = new DriveIOSim();
    AtomicBoolean visible = new AtomicBoolean(true);
    Drive drive = new Drive(io, () -> visible.get() ? io.readVision() : Optional.empty());
    BayAlignment command = commandFor(drive);
    drive.periodic();
    command.initialize();
    step(drive, command);
    assertFalse(command.isFinished());
    visible.set(false);
    for (int i = 0; i < 60 && !command.isFinished(); i++) {
      step(drive, command);
    }
    assertTrue(command.isFinished());
    DriveIO.Inputs inputs = new DriveIO.Inputs();
    io.updateInputs(inputs);
    assertEquals(0.0, inputs.leftFrontOutput);
    assertEquals(0.0, inputs.rightFrontOutput);
  }

  private void step(Drive drive, BayAlignment command) {
    SimHooks.stepTiming(0.02);
    drive.periodic();
    command.execute();
  }

  private BayAlignment commandFor(Drive drive) {
    return new BayAlignment(drive, id -> Optional.of(DriveIOSim.SIM_BAY),
        new int[] {DriveIOSim.SIM_BAY_ID}, 0.50, 0.65);
  }
}
