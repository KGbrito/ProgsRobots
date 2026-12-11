package frc.robot.subsystems.elevator;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class ElevatorTest {
  @BeforeEach
  void enableTeleop() {
    assertTrue(HAL.initialize(500, 0));
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAutonomous(false);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
  }

  @AfterEach
  void resetDriverStation() {
    DriverStationSim.resetData();
    DriverStationSim.notifyNewData();
  }

  @Test
  void reachesBothBenchLevelsWithoutJumping() {
    ElevatorSim io = new ElevatorSim();
    Elevator elevator = new Elevator(io);
    elevator.levelTwo().initialize();
    for (int i = 0; i < 280; i++) {
      double previous = io.positionMeters();
      elevator.periodic();
      assertTrue(Math.abs(io.positionMeters() - previous) <= 0.000500001);
    }
    assertEquals(0.10, io.positionMeters(), 0.001);
    elevator.levelOne().initialize();
    for (int i = 0; i < 150; i++) {
      elevator.periodic();
    }
    assertEquals(0.05, io.positionMeters(), 0.001);
  }

  @Test
  void stopsOutsideTravelAndRequiresANewCommand() {
    Probe io = new Probe();
    Elevator elevator = new Elevator(io);
    elevator.levelTwo().initialize();
    for (int i = 0; i < 30; i++) {
      elevator.periodic();
    }
    assertTrue(io.volts > 0.0 && io.volts <= 1.5);
    io.meters = 0.121;
    elevator.periodic();
    assertEquals(0.0, io.volts);
    io.meters = 0.09;
    elevator.periodic();
    assertEquals(0.0, io.volts);
  }

  private static final class Probe implements Elevator.IO {
    private double meters;
    private double volts;

    @Override
    public boolean isReady() {
      return true;
    }

    @Override
    public double positionMeters() {
      return meters;
    }

    @Override
    public void setVoltage(double volts) {
      this.volts = volts;
    }
  }
}
