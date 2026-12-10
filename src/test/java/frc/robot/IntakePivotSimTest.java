package frc.robot;

import static edu.wpi.first.units.Units.Rotations;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.unmanaged.Unmanaged;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.Constants.IntakeConstants;
import frc.robot.subsystems.intake.IntakePivot;
import org.junit.jupiter.api.Test;

class IntakePivotSimTest {
  /** Close enough to a target to count as there, in rotations (about 1.4 degrees). */
  private static final double kTolRot = 0.004;
  @Test
  void pivotGoesDownInAboutTwoSecondsAndBackUp() throws InterruptedException {
    HAL.initialize(500, 0);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(false);
    CommandScheduler scheduler = CommandScheduler.getInstance();
    scheduler.cancelAll();
    scheduler.unregisterAllSubsystems();

    IntakePivot pivot = new IntakePivot();
    pivot.setDefaultCommand(pivot.up());
    runLoops(5);

    // The gearing, feedback sensor and limits reached the hardware. Read after a few loops: right
    // after construction the simulated devices may not have their config yet.
    TalonFX motor = new TalonFX(IntakeConstants.kPivotMotorId, Constants.kUpperCanBus);
    TalonFXConfiguration motorConfig = new TalonFXConfiguration();
    motor.getConfigurator().refresh(motorConfig);
    assertEquals(112.5, motorConfig.Feedback.RotorToSensorRatio, 1e-3);
    assertEquals(1.0, motorConfig.Feedback.SensorToMechanismRatio, 1e-6);
    assertEquals(IntakeConstants.kPivotEncoderId, motorConfig.Feedback.FeedbackRemoteSensorID);
    assertEquals(FeedbackSensorSourceValue.FusedCANcoder, motorConfig.Feedback.FeedbackSensorSource);
    // YAMS skips motor inversion in simulation on purpose, so it reads not inverted here even
    // though the robot gets kPivotMotorInverted.
    assertEquals(InvertedValue.CounterClockwise_Positive, motorConfig.MotorOutput.Inverted);
    assertEquals(NeutralModeValue.Coast, motorConfig.MotorOutput.NeutralMode);
    assertEquals(
        IntakeConstants.kPivotSoftLimitUpRot,
        motorConfig.SoftwareLimitSwitch.ReverseSoftLimitThreshold,
        1e-3);
    assertEquals(
        IntakeConstants.kPivotSoftLimitDownRot,
        motorConfig.SoftwareLimitSwitch.ForwardSoftLimitThreshold,
        1e-3);
    CANcoderConfiguration encoderConfig = new CANcoderConfiguration();
    new CANcoder(IntakeConstants.kPivotEncoderId, Constants.kUpperCanBus)
        .getConfigurator()
        .refresh(encoderConfig);
    assertEquals(1.0, encoderConfig.MagnetSensor.AbsoluteSensorDiscontinuityPoint, 1e-6);

    DriverStationSim.setEnabled(true);
    runLoops(25);
    assertEquals(IntakeConstants.kPivotUpRot, rot(pivot), kTolRot, "starts and holds up");

    // Down: should arrive in about 2 s and stay there.
    scheduler.schedule(pivot.down());
    long downMs = msUntilNear(pivot, IntakeConstants.kPivotDownRot, 5000);
    System.out.printf("RESULT pivot up to down: %d ms%n", downMs);
    assertTrue(downMs >= 0, "pivot reached down, at " + rot(pivot));
    assertTrue(
        downMs >= 1700 && downMs <= 2600,
        "up to down takes about 2 s, took " + downMs + " ms");
    runLoops(25);
    assertEquals(IntakeConstants.kPivotDownRot, rot(pivot), kTolRot, "holds down");

    // Release: the default command brings it back up.
    scheduler.cancelAll();
    long upMs = msUntilNear(pivot, IntakeConstants.kPivotUpRot, 5000);
    System.out.printf("RESULT pivot down to up: %d ms%n", upMs);
    assertTrue(upMs >= 0, "pivot returned up, at " + rot(pivot));

    scheduler.cancelAll();
    scheduler.unregisterAllSubsystems();
  }

  private static double rot(IntakePivot pivot) {
    return pivot.getAngle().in(Rotations);
  }

  /**
   * Loops until the pivot is within tolerance of target; returns elapsed wall-clock ms, or -1. The
   * simulated devices run on wall-clock time and each loop takes longer than its 20 ms sleep, so
   * counting loops would undercount.
   */
  private static long msUntilNear(IntakePivot pivot, double target, long timeoutMs)
      throws InterruptedException {
    long start = System.nanoTime();
    long elapsedMs = 0;
    while (elapsedMs <= timeoutMs) {
      runLoops(1);
      elapsedMs = (System.nanoTime() - start) / 1_000_000;
      if (Math.abs(rot(pivot) - target) < kTolRot) {
        return elapsedMs;
      }
    }
    return -1;
  }

  /** Runs the scheduler in real time; simulated CTRE devices run on wall-clock time. */
  private static void runLoops(int loops) throws InterruptedException {
    for (int i = 0; i < loops; i++) {
      DriverStationSim.notifyNewData();
      DriverStation.refreshData();
      Unmanaged.feedEnable(100);
      CommandScheduler.getInstance().run();
      Thread.sleep(20);
    }
  }
}
