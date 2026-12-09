package frc.robot;

import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.unmanaged.Unmanaged;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.Constants.IntakeConstants;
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
    // The velocity loop holds the intake speed, within 50 rpm unloaded.
    double intakeRpm = roller.getSpeed().in(RPM);
    assertEquals(IntakeConstants.kRollerIntakeRpm, intakeRpm, 50, "roller intake speed");

    scheduler.schedule(roller.stop());
    runLoops(50);
    assertTrue(
        Math.abs(roller.getSpeed().in(RotationsPerSecond)) < 0.3,
        "roller stopped, got " + roller.getSpeed());

    scheduler.schedule(roller.eject());
    runLoops(50);
    double ejectRpm = roller.getSpeed().in(RPM);
    assertEquals(IntakeConstants.kRollerEjectRpm, ejectRpm, 50, "roller eject speed");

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
