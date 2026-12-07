package frc.robot;

import static edu.wpi.first.units.Units.RotationsPerSecond;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.unmanaged.Unmanaged;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.intake.IntakeRoller;
import org.junit.jupiter.api.Test;

class IntakeSimTest {
  @Test
  void rollerSpinsInStopsAndSpinsOut() throws InterruptedException {
    HAL.initialize(500, 0);
    DriverStationSim.setDsAttached(true);
    // Start disabled like the real robot.
    DriverStationSim.setEnabled(false);
    // Other tests in this JVM may have left subsystems and commands registered.
    CommandScheduler scheduler = CommandScheduler.getInstance();
    scheduler.cancelAll();
    scheduler.unregisterAllSubsystems();

    IntakeRoller roller = new IntakeRoller();

    runLoops(5);
    DriverStationSim.setEnabled(true);
    runLoops(5);

    scheduler.schedule(roller.intake());
    runLoops(50);
    // Full power through 4.5:1 is about 22 rotations/s unloaded.
    double intakeRps = roller.getSpeed().in(RotationsPerSecond);
    assertTrue(intakeRps > 15, "roller spins in at full power, got " + intakeRps);

    scheduler.schedule(roller.stop());
    runLoops(50);
    assertTrue(
        Math.abs(roller.getSpeed().in(RotationsPerSecond)) < 0.3,
        "roller stopped, got " + roller.getSpeed());

    scheduler.schedule(roller.eject());
    runLoops(50);
    double ejectRps = roller.getSpeed().in(RotationsPerSecond);
    assertTrue(ejectRps < -15, "roller spins out at full power, got " + ejectRps);

    scheduler.cancelAll();
    scheduler.unregisterAllSubsystems();
  }

  /**
   * Runs the scheduler in real time. Simulated CTRE devices run their closed loops and motion
   * profiles on wall-clock time, so stepping time faster than real leaves them behind.
   */
  private static void runLoops(int loops) throws InterruptedException {
    for (int i = 0; i < loops; i++) {
      DriverStationSim.notifyNewData();
      DriverStation.refreshData();
      // Keeps simulated CTRE motors enabled even if a loop runs long.
      Unmanaged.feedEnable(100);
      CommandScheduler.getInstance().run();
      Thread.sleep(20);
    }
  }
}
