package frc.robot.subsystems.shooter;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.KickerConstants;
import frc.robot.util.KrakenX44;

/** The kicker: one Kraken X44 (ID 58) that feeds game pieces into the shooter, open loop. */
public class Kicker extends SubsystemBase {
  private final TalonFX m_motor = KrakenX44.create(KickerConstants.kMotorId, Constants.kUpperCanBus);
  // Plain duty cycle (no FOC): a fraction of battery voltage, so about that fraction of free speed.
  private final DutyCycleOut m_feed =
      new DutyCycleOut(KickerConstants.kFeedDutyCycle).withEnableFOC(false);
  private final DutyCycleOut m_reverse =
      new DutyCycleOut(KickerConstants.kReverseDutyCycle).withEnableFOC(false);
  private final NeutralOut m_stop = new NeutralOut();

  // Normal limits, and the higher stator limit used only while reversing.
  private final CurrentLimitsConfigs m_normalLimits =
      new CurrentLimitsConfigs()
          .withStatorCurrentLimit(KickerConstants.kStatorCurrentLimitAmps)
          .withStatorCurrentLimitEnable(true)
          .withSupplyCurrentLimit(KickerConstants.kSupplyCurrentLimitAmps)
          .withSupplyCurrentLimitEnable(true);
  private final CurrentLimitsConfigs m_reverseLimits =
      new CurrentLimitsConfigs()
          .withStatorCurrentLimit(KickerConstants.kReverseStatorCurrentLimitAmps)
          .withStatorCurrentLimitEnable(true)
          .withSupplyCurrentLimit(KickerConstants.kSupplyCurrentLimitAmps)
          .withSupplyCurrentLimitEnable(true);

  public Kicker() {
    TalonFXConfiguration config = new TalonFXConfiguration();
    config.MotorOutput.Inverted =
        KickerConstants.kMotorInverted
            ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;
    config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    config.CurrentLimits = m_normalLimits;
    m_motor.getConfigurator().apply(config);
  }

  /** Runs the kicker at the feed output while running. */
  public Command feed() {
    return run(() -> m_motor.setControl(m_feed)).withName("Kicker feed");
  }

  /**
   * Runs the kicker backward at full output while running, with the stator limit raised to 80 A.
   * The normal limit comes back when it ends. The limit changes are sent without waiting for the
   * motor to confirm, so they don't stall the robot loop.
   */
  public Command reverse() {
    return startEnd(
            () -> {
              m_motor.getConfigurator().apply(m_reverseLimits, 0);
              m_motor.setControl(m_reverse);
            },
            () -> m_motor.getConfigurator().apply(m_normalLimits, 0))
        .withName("Kicker reverse");
  }

  /** Lets the kicker coast. Use as the default command. */
  public Command stop() {
    return run(() -> m_motor.setControl(m_stop)).withName("Kicker stop");
  }

  /** The output the kicker is commanding: the feed or reverse fraction, or 0 while stopped. */
  public double getCommandedOutput() {
    var applied = m_motor.getAppliedControl();
    if (applied == m_feed) {
      return m_feed.Output;
    }
    if (applied == m_reverse) {
      return m_reverse.Output;
    }
    return 0.0;
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("Kicker/commandedOutput", getCommandedOutput());
    SmartDashboard.putNumber("Kicker/dutyCycle", m_motor.getDutyCycle().getValueAsDouble());
    SmartDashboard.putNumber("Kicker/rpm", m_motor.getVelocity().getValueAsDouble() * 60.0);
    SmartDashboard.putNumber("Kicker/statorAmps", m_motor.getStatorCurrent().getValueAsDouble());
  }
}
