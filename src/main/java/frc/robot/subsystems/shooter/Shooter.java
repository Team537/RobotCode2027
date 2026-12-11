package frc.robot.subsystems.shooter;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Pounds;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.Pair;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.function.DoubleSupplier;
import frc.robot.Constants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.util.KrakenX44;
import yams.gearing.GearBox;
import yams.gearing.MechanismGearing;
import yams.mechanisms.config.FlyWheelConfig;
import yams.mechanisms.velocity.FlyWheel;
import yams.motorcontrollers.SmartMotorController;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.SmartMotorControllerConfig.ControlMode;
import yams.motorcontrollers.SmartMotorControllerConfig.MotorMode;
import yams.motorcontrollers.SmartMotorControllerConfig.TelemetryVerbosity;
import yams.motorcontrollers.remote.TalonFXWrapper;

/**
 * The shooter wheel: two Kraken X44s on one shaft. The lead (ID 8) holds a set speed with its own
 * velocity loop; the follower (ID 52) copies the lead's output, opposed, since it's mounted facing
 * the other way.
 */
public class Shooter extends SubsystemBase {
  private final FlyWheel m_wheel;
  private final TalonFX m_follower;
  private final Debouncer m_atSpeed =
      new Debouncer(ShooterConstants.kAtSpeedSettleSeconds, Debouncer.DebounceType.kRising);
  private double m_targetRpm = 0;

  public Shooter() {
    // YAMS sets up the follower to follow but doesn't configure it, so give it its own limits,
    // coast and its Phoenix Tuner direction here.
    m_follower = KrakenX44.create(ShooterConstants.kFollowerMotorId, Constants.kUpperCanBus);
    TalonFXConfiguration followerConfig = new TalonFXConfiguration();
    followerConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    followerConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    followerConfig.CurrentLimits.StatorCurrentLimit = ShooterConstants.kStatorCurrentLimitAmps;
    followerConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    followerConfig.CurrentLimits.SupplyCurrentLimit = ShooterConstants.kSupplyCurrentLimitAmps;
    followerConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    m_follower.getConfigurator().apply(followerConfig);

    SmartMotorControllerConfig motorConfig =
        new SmartMotorControllerConfig(this)
            .withControlMode(ControlMode.CLOSED_LOOP)
            .withClosedLoopController(ShooterConstants.kKp, 0, 0)
            .withFeedforward(new SimpleMotorFeedforward(ShooterConstants.kKs, ShooterConstants.kKv))
            .withGearing(new MechanismGearing(GearBox.fromStages(ShooterConstants.kGearStages)))
            .withMotorInverted(ShooterConstants.kLeadMotorInverted)
            .withFollowers(Pair.of(m_follower, ShooterConstants.kFollowerOpposesLead))
            // Coast so the wheel spins down on its own instead of braking hard.
            .withIdleMode(MotorMode.COAST)
            .withStatorCurrentLimit(Amps.of(ShooterConstants.kStatorCurrentLimitAmps))
            .withSupplyCurrentLimit(Amps.of(ShooterConstants.kSupplyCurrentLimitAmps))
            // Sim only: a rough guess at the wheel.
            .withMomentOfInertia(Inches.of(2), Pounds.of(4))
            .withTelemetry("ShooterMotor", TelemetryVerbosity.HIGH);

    SmartMotorController lead =
        new TalonFXWrapper(
            KrakenX44.create(ShooterConstants.kLeadMotorId, Constants.kUpperCanBus),
            DCMotor.getKrakenX44(2),
            motorConfig);

    m_wheel =
        new FlyWheel(
            new FlyWheelConfig()
                .withDiameter(Inches.of(4))
                .withTelemetry("Shooter", TelemetryVerbosity.HIGH),
            lead);
  }

  /** Spins the shooter at the base shooting speed while running. */
  public Command spin() {
    return spin(() -> ShooterConstants.kShootRpm);
  }

  /**
   * Spins the shooter while running, following a speed that can change as it runs.
   *
   * @param rpm target speed, read every loop; negative is the shooting direction
   */
  public Command spin(DoubleSupplier rpm) {
    return m_wheel
        .run(
            () -> {
              m_targetRpm = rpm.getAsDouble();
              return RPM.of(m_targetRpm);
            })
        .beforeStarting(
            () -> {
              m_targetRpm = rpm.getAsDouble();
              m_atSpeed.calculate(false);
            })
        .withName("Shooter spin");
  }

  /** Lets the shooter coast down. Use as the default command. */
  public Command stop() {
    return m_wheel
        .setVoltage(Volts.zero())
        .beforeStarting(() -> m_targetRpm = 0)
        .withName("Shooter stop");
  }

  /** True once the shooter has held close to its target speed for a moment. */
  public boolean isAtSpeed() {
    return m_targetRpm != 0
        && m_atSpeed.calculate(
            Math.abs(getSpeed().in(RPM) - m_targetRpm) < ShooterConstants.kAtSpeedToleranceRpm);
  }

  /** Shooter speed, as the lead motor reads it. */
  public AngularVelocity getSpeed() {
    return m_wheel.getSpeed();
  }

  @Override
  public void periodic() {
    m_wheel.updateTelemetry();
    SmartDashboard.putNumber("Shooter/leadRpm", getSpeed().in(RPM));
    // In the follower's own (clockwise positive) direction: should also read negative.
    SmartDashboard.putNumber(
        "Shooter/followerRpm", m_follower.getVelocity().getValueAsDouble() * 60.0);
    SmartDashboard.putNumber("Shooter/targetRpm", m_targetRpm);
  }

  @Override
  public void simulationPeriodic() {
    m_wheel.simIterate();
  }
}
