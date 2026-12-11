package frc.robot.subsystems.turret;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.TurretConstants;
import frc.robot.util.KrakenX44;
import java.util.Optional;
import java.util.function.Supplier;

/**
 * The turret: one Kraken X44 (ID 56) through 41.67:1. Its angle is zeroed wherever it sits when
 * the robot code starts, so point it robot-forward before powering on. Angles and speeds here are
 * at the turret, not the motor (the Talon divides by the gear ratio itself), counterclockwise
 * positive seen from above.
 *
 * <p>It can travel from 225 degrees clockwise to 135 degrees counterclockwise of zero. That's
 * exactly one turn, so every heading has one reachable angle, and both ends point the same way.
 * When the asked-for heading crosses that direction, the reachable angle jumps a full turn and the
 * turret swings all the way around to it.
 */
public class Turret extends SubsystemBase {
  private final TalonFX m_motor = KrakenX44.create(TurretConstants.kMotorId, Constants.kUpperCanBus);
  private final MotionMagicVoltage m_request = new MotionMagicVoltage(0).withEnableFOC(false);

  /** Where the turret is being sent, degrees from zero, always within the endpoints. */
  private double m_goalDeg = 0.0;

  public Turret() {
    TalonFXConfiguration config = new TalonFXConfiguration();
    config.MotorOutput.Inverted =
        TurretConstants.kMotorInverted
            ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.Feedback.SensorToMechanismRatio = TurretConstants.kGearRatio;
    config.Slot0.kS = TurretConstants.kKs;
    config.Slot0.kV = TurretConstants.kKv;
    config.Slot0.kP = TurretConstants.kKp;
    config.Slot0.kD = TurretConstants.kKd;
    // Motion Magic caps the turret at 135 deg/s however far it has to go.
    config.MotionMagic.MotionMagicCruiseVelocity = TurretConstants.kMaxDegPerSec / 360.0;
    config.MotionMagic.MotionMagicAcceleration = TurretConstants.kAccelDegPerSec2 / 360.0;
    // Backstop: the Talon itself refuses to drive past the endpoints (plus a small margin).
    config.SoftwareLimitSwitch.ForwardSoftLimitThreshold =
        (TurretConstants.kMaxCcwDeg + TurretConstants.kSoftLimitMarginDeg) / 360.0;
    config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ReverseSoftLimitThreshold =
        (TurretConstants.kMaxCwDeg - TurretConstants.kSoftLimitMarginDeg) / 360.0;
    config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    config.CurrentLimits.StatorCurrentLimit = TurretConstants.kStatorCurrentLimitAmps;
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = TurretConstants.kSupplyCurrentLimitAmps;
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    m_motor.getConfigurator().apply(config);
    // Wherever it is now is 0 degrees.
    m_motor.setPosition(0);
  }

  /**
   * Points the turret at a field direction while running, turning to make up for the robot
   * turning. With no direction (stick idle) it parks at the middle of its travel.
   *
   * @param fieldDirection direction to point, relative to the field (0 = away from the driver,
   *     counterclockwise positive), or empty to park
   * @param robotHeading the robot's heading on the same field frame
   */
  public Command aimAtField(
      Supplier<Optional<Rotation2d>> fieldDirection, Supplier<Rotation2d> robotHeading) {
    return run(() -> {
          Optional<Rotation2d> direction = fieldDirection.get();
          m_goalDeg =
              direction.isPresent()
                  ? solve(
                      direction.get().minus(robotHeading.get()).getDegrees()
                          + TurretConstants.kAimOffsetDeg,
                      m_goalDeg)
                  : TurretConstants.kIdleDeg;
          m_motor.setControl(m_request.withPosition(m_goalDeg / 360.0));
        })
        .withName("Turret aim");
  }

  /**
   * Picks the turret angle that points at a robot-relative heading and is within the endpoints.
   * There is normally exactly one; right at the endpoint direction both ends work (give or take the
   * hysteresis), and it keeps whichever is closer to where it's already headed.
   */
  static double solve(double robotRelativeDeg, double currentGoalDeg) {
    double lo = TurretConstants.kMaxCwDeg;
    double hi = TurretConstants.kMaxCcwDeg;
    double hyst = TurretConstants.kEndpointHysteresisDeg;
    // Wrap into [lo, lo + 360).
    double base = lo + MathUtil.inputModulus(robotRelativeDeg - lo, 0.0, 360.0);
    double best = Double.NaN;
    for (double candidate : new double[] {base - 360.0, base, base + 360.0}) {
      if (candidate < lo - hyst || candidate > hi + hyst) {
        continue;
      }
      if (Double.isNaN(best)
          || Math.abs(candidate - currentGoalDeg) < Math.abs(best - currentGoalDeg)) {
        best = candidate;
      }
    }
    return best;
  }

  /** Turret angle in degrees from where it started, counterclockwise positive. */
  public double getAngleDeg() {
    return m_motor.getPosition().getValueAsDouble() * 360.0;
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("Turret/angleDeg", getAngleDeg());
    SmartDashboard.putNumber("Turret/goalDeg", m_goalDeg);
    SmartDashboard.putNumber(
        "Turret/speedDegPerSec", m_motor.getVelocity().getValueAsDouble() * 360.0);
    SmartDashboard.putNumber("Turret/statorAmps", m_motor.getStatorCurrent().getValueAsDouble());
  }
}
