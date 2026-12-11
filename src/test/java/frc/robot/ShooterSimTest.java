package frc.robot;

import static edu.wpi.first.units.Units.RPM;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.ControlModeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.unmanaged.Unmanaged;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.KickerConstants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.subsystems.shooter.Kicker;
import frc.robot.subsystems.shooter.Shooter;
import org.junit.jupiter.api.Test;

/** Holding Y: the shooter spins up to its speed first, then the kicker feeds at 50%. */
class ShooterSimTest {
  @Test
  void shooterSpinsUpThenKickerFeeds() throws InterruptedException {
    HAL.initialize(500, 0);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(false);
    CommandScheduler scheduler = CommandScheduler.getInstance();
    scheduler.cancelAll();
    scheduler.unregisterAllSubsystems();

    Shooter shooter = new Shooter();
    Kicker kicker = new Kicker();
    shooter.setDefaultCommand(shooter.stop());
    kicker.setDefaultCommand(kicker.stop());
    runLoops(5);

    TalonFX lead = new TalonFX(ShooterConstants.kLeadMotorId, Constants.kUpperCanBus);
    TalonFX follower = new TalonFX(ShooterConstants.kFollowerMotorId, Constants.kUpperCanBus);
    TalonFXConfiguration followerConfig = new TalonFXConfiguration();
    follower.getConfigurator().refresh(followerConfig);
    assertEquals(
        InvertedValue.Clockwise_Positive,
        followerConfig.MotorOutput.Inverted,
        "follower keeps its Phoenix Tuner direction");

    DriverStationSim.setEnabled(true);
    runLoops(5);
    Command shoot =
        shooter
            .spin()
            .alongWith(
                Commands.waitUntil(shooter::isAtSpeed)
                    .withTimeout(ShooterConstants.kKickerMaxWaitSeconds)
                    .andThen(kicker.feed()));
    scheduler.schedule(shoot);

    // Kicker waits while the shooter spins up.
    runLoops(2);
    assertEquals(0.0, kicker.getCommandedOutput(), 0.01,
        "kicker waits for the shooter");
    assertEquals(
        ControlModeValue.Follower,
        follower.getControlMode().refresh().getValue(),
        "follower follows the lead");
    // Opposed: the two motors' outputs turn opposite ways, matching their opposite mounting.
    assertTrue(
        lead.getAppliedRotorPolarity().refresh().getValue()
            != follower.getAppliedRotorPolarity().refresh().getValue(),
        "follower turns opposite to the lead: lead "
            + lead.getAppliedRotorPolarity().getValue()
            + ", follower "
            + follower.getAppliedRotorPolarity().getValue());

    runLoops(100);
    double rpm = shooter.getSpeed().in(RPM);
    System.out.printf("RESULT shooter %.1f rpm, kicker output %.2f%n",
        rpm, kicker.getCommandedOutput());
    // Within 2.5% of target: the simulated wheel has no friction, so the static-friction push (kS) carries
    // it past the target (about kS / kP). What matters here is the direction.
    assertEquals(ShooterConstants.kShootRpm, rpm, Math.abs(ShooterConstants.kShootRpm) * 0.025, "shooter at its speed, negative");
    assertEquals(KickerConstants.kFeedDutyCycle,
        kicker.getCommandedOutput(), 0.02, "kicker feeding at its duty cycle");

    // Release Y: both coast down.
    scheduler.cancel(shoot);
    runLoops(5);
    assertEquals(0.0, kicker.getCommandedOutput(), 0.01,
        "kicker stops on release");
    assertEquals(0.0, lead.getMotorVoltage().refresh().getValueAsDouble(), 0.05,
        "shooter coasts on release");

    scheduler.cancelAll();
    scheduler.unregisterAllSubsystems();
  }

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
