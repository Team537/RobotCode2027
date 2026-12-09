package frc.robot;

import static edu.wpi.first.units.Units.RotationsPerSecond;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.unmanaged.Unmanaged;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.Constants.IntakeConstants;
import frc.robot.subsystems.intake.IntakeRoller;
import org.junit.jupiter.api.Test;

/** Checks how much current the intake draws, since every motor is on a 40 A breaker. */
class IntakeCurrentTest {
  @Test
  void intakeCurrentDraw() throws InterruptedException {
    HAL.initialize(500, 0);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(false);
    CommandScheduler scheduler = CommandScheduler.getInstance();
    IntakeRoller roller = new IntakeRoller();
    TalonFX rollerMotor = new TalonFX(IntakeConstants.kRollerMotorId, Constants.kUpperCanBus);

    runLoops(5, null);
    DriverStationSim.setEnabled(true);
    runLoops(5, null);

    // Roller spin-up from rest to the intake speed.
    Peak rollerPeak = new Peak(rollerMotor);
    scheduler.schedule(roller.intake());
    int spinUpLoops = -1;
    double targetRps = IntakeConstants.kRollerIntakeRpm / 60.0;
    for (int i = 0; i < 50; i++) {
      runLoops(1, rollerPeak);
      if (spinUpLoops < 0 && roller.getSpeed().in(RotationsPerSecond) > 0.9 * targetRps) {
        spinUpLoops = i + 1;
      }
    }
    System.out.printf(
        "RESULT roller spin-up to 90%%: %d ms, final %.1f rps, peak stator %.1f A, peak supply %.1f A%n",
        spinUpLoops * 20, roller.getSpeed().in(RotationsPerSecond), rollerPeak.stator, rollerPeak.supply);

    // The limits and neutral mode actually reached the motor controllers.
    TalonFXConfiguration rollerConfig = new TalonFXConfiguration();
    rollerMotor.getConfigurator().refresh(rollerConfig);
    assertEquals(IntakeConstants.kRollerCurrentLimitAmps, rollerConfig.CurrentLimits.StatorCurrentLimit, 0.5);
    assertEquals(IntakeConstants.kRollerSupplyCurrentLimitAmps, rollerConfig.CurrentLimits.SupplyCurrentLimit, 0.5);
    assertEquals(
        IntakeConstants.kRollerSupplyCurrentLowerLimitAmps,
        rollerConfig.CurrentLimits.SupplyCurrentLowerLimit,
        0.5);
    assertEquals(
        IntakeConstants.kRollerSupplyCurrentLowerTimeSec,
        rollerConfig.CurrentLimits.SupplyCurrentLowerTime,
        0.01);
    assertTrue(rollerConfig.CurrentLimits.SupplyCurrentLimitEnable);
    assertTrue(rollerConfig.CurrentLimits.StatorCurrentLimitEnable);
    assertEquals(NeutralModeValue.Coast, rollerConfig.MotorOutput.NeutralMode);
    // 2:1 gearing, so Phoenix Tuner's velocity reads in roller rotations/s.
    assertEquals(2.0, rollerConfig.Feedback.SensorToMechanismRatio, 1e-6);
    // The TalonFX stores gains with limited precision: 0.1 reads back as 0.0996.
    assertEquals(IntakeConstants.kRollerKp, rollerConfig.Slot0.kP, 1e-3);
    assertEquals(IntakeConstants.kRollerKs, rollerConfig.Slot0.kS, 1e-3);
    assertEquals(IntakeConstants.kRollerKv, rollerConfig.Slot0.kV, 1e-3);

    scheduler.cancelAll();
    scheduler.unregisterAllSubsystems();
  }

  /**
   * A game piece dragging the roller down: holds a motor at a fixed speed at 12 V and compares the
   * motor current (torque) and battery current under three limits. CTRE sim enforces the supply
   * limit but not its timed lower step, so "after 1 s" is modeled as a flat lower limit.
   */
  @Test
  void rollerTorqueUnderLoad() throws InterruptedException {
    HAL.initialize(500, 0);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();

    TalonFXConfiguration statorOnly = new TalonFXConfiguration();
    statorOnly.CurrentLimits.StatorCurrentLimit = IntakeConstants.kRollerCurrentLimitAmps;
    statorOnly.CurrentLimits.SupplyCurrentLimitEnable = false;
    TalonFXConfiguration firstSecond = new TalonFXConfiguration();
    firstSecond.CurrentLimits.StatorCurrentLimit = IntakeConstants.kRollerCurrentLimitAmps;
    firstSecond.CurrentLimits.SupplyCurrentLimit = IntakeConstants.kRollerSupplyCurrentLimitAmps;
    firstSecond.CurrentLimits.SupplyCurrentLowerLimit = IntakeConstants.kRollerSupplyCurrentLimitAmps;
    TalonFXConfiguration afterOneSecond = new TalonFXConfiguration();
    afterOneSecond.CurrentLimits.StatorCurrentLimit = IntakeConstants.kRollerCurrentLimitAmps;
    afterOneSecond.CurrentLimits.SupplyCurrentLimit =
        IntakeConstants.kRollerSupplyCurrentLowerLimitAmps;
    afterOneSecond.CurrentLimits.SupplyCurrentLowerLimit =
        IntakeConstants.kRollerSupplyCurrentLowerLimitAmps;

    double freeRps = DCMotor.getKrakenX60(1).freeSpeedRadPerSec / (2 * Math.PI);
    for (double fraction : new double[] {0, 0.1, 0.25, 0.5, 0.75, 0.9}) {
      double[] none = holdAtSpeed(60, statorOnly, fraction * freeRps);
      double[] first = holdAtSpeed(61, firstSecond, fraction * freeRps);
      double[] after = holdAtSpeed(62, afterOneSecond, fraction * freeRps);
      System.out.printf(
          "RESULT roller at %3.0f%% speed, motor A / battery A: stator limit only %5.1f / %5.1f,"
              + " first 1 s %5.1f / %5.1f, after 1 s %5.1f / %5.1f%n",
          fraction * 100, none[0], none[1], first[0], first[1], after[0], after[1]);
      if (fraction == 0) {
        // Gripping a stalled game piece gets the full stator limit at every stage.
        assertEquals(IntakeConstants.kRollerCurrentLimitAmps, after[0], 3.0);
      }
      assertTrue(first[1] <= IntakeConstants.kRollerSupplyCurrentLimitAmps + 2.0);
      assertTrue(after[1] <= IntakeConstants.kRollerSupplyCurrentLowerLimitAmps + 2.0);
    }
  }

  /** Motor and battery current after 0.5 s at a fixed rotor speed and 12 V. */
  private static double[] holdAtSpeed(int id, TalonFXConfiguration config, double rotorRps)
      throws InterruptedException {
    try (TalonFX motor = new TalonFX(id)) {
      motor.getConfigurator().apply(config);
      var sim = motor.getSimState();
      for (int i = 0; i < 25; i++) {
        Unmanaged.feedEnable(100);
        sim.setSupplyVoltage(12);
        sim.setRotorVelocity(rotorRps);
        motor.setControl(new VoltageOut(12));
        Thread.sleep(20);
      }
      double[] out = {
        motor.getStatorCurrent().refresh().getValueAsDouble(),
        motor.getSupplyCurrent().refresh().getValueAsDouble()
      };
      motor.setControl(new VoltageOut(0));
      return out;
    }
  }

  /** Highest current seen on one motor. */
  private static class Peak {
    final TalonFX motor;
    double stator;
    double supply;

    Peak(TalonFX motor) {
      this.motor = motor;
    }

    void sample() {
      stator = Math.max(stator, Math.abs(motor.getStatorCurrent().refresh().getValueAsDouble()));
      supply = Math.max(supply, Math.abs(motor.getSupplyCurrent().refresh().getValueAsDouble()));
    }
  }

  /** Runs the scheduler in real time; simulated CTRE devices run on wall-clock time. */
  private static void runLoops(int loops, Peak peak) throws InterruptedException {
    for (int i = 0; i < loops; i++) {
      DriverStationSim.notifyNewData();
      DriverStation.refreshData();
      Unmanaged.feedEnable(100);
      CommandScheduler.getInstance().run();
      Thread.sleep(20);
      if (peak != null) {
        peak.sample();
      }
    }
  }
}
