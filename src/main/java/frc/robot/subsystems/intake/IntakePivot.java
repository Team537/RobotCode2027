package frc.robot.subsystems.intake;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Pounds;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.util.KrakenX44;
import yams.gearing.GearBox;
import yams.gearing.MechanismGearing;
import yams.mechanisms.config.PivotConfig;
import yams.mechanisms.positional.Pivot;
import yams.motorcontrollers.SmartMotorController;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.SmartMotorControllerConfig.ControlMode;
import yams.motorcontrollers.SmartMotorControllerConfig.MotorMode;
import yams.motorcontrollers.SmartMotorControllerConfig.TelemetryVerbosity;
import yams.motorcontrollers.remote.TalonFXWrapper;

/**
 * Swings the intake between up (stowed) and down (intaking). The TalonFX follows a motion profile
 * to each position and holds it, closing the loop on the CANcoder so the pivot knows where it is
 * at power-on.
 */
public class IntakePivot extends SubsystemBase {
  private final Pivot m_pivot;
  private final SmartMotorController m_motor;
  private final CANcoder m_encoder;
  private boolean m_holdingStow = false;
  /** Where the intake was when the push started: the stop, as the CANcoder actually reads it. */
  private double m_holdStartRot = IntakeConstants.kPivotStowStopRot;
  /** True once the pivot has sat still near the top for a moment. */
  private final Debouncer m_stalledNearTop =
      new Debouncer(IntakeConstants.kPivotStoppedSeconds, Debouncer.DebounceType.kRising);

  public IntakePivot() {
    MechanismGearing gearing =
        new MechanismGearing(GearBox.fromStages(IntakeConstants.kPivotGearStages));
    CANcoder encoder = new CANcoder(IntakeConstants.kPivotEncoderId, Constants.kUpperCanBus);

    SmartMotorControllerConfig motorConfig =
        new SmartMotorControllerConfig(this)
            .withControlMode(ControlMode.CLOSED_LOOP)
            .withClosedLoopController(IntakeConstants.kPivotKp, 0, 0)
            .withFeedforward(
                new SimpleMotorFeedforward(IntakeConstants.kPivotKs, IntakeConstants.kPivotKv))
            .withTrapezoidalProfile(
                RotationsPerSecond.of(IntakeConstants.kPivotCruiseRps),
                RotationsPerSecondPerSecond.of(IntakeConstants.kPivotAccelRpsPerSec))
            .withGearing(gearing)
            .withMotorInverted(IntakeConstants.kPivotMotorInverted)
            // The CANcoder sits on the pivot shaft. Its direction and magnet offset are left as
            // set in Phoenix Tuner; only its range changes, to [0, 1), so the travel between up
            // and down doesn't cross the wrap point.
            .withExternalEncoder(encoder)
            .withExternalEncoderDiscontinuityPoint(Rotations.of(1))
            .withSoftLimits(
                Rotations.of(IntakeConstants.kPivotSoftLimitUpRot),
                Rotations.of(IntakeConstants.kPivotSoftLimitDownRot))
            // Coast when disabled so the intake can be moved by hand. While enabled, the PID holds it.
            .withIdleMode(MotorMode.COAST)
            .withStatorCurrentLimit(Amps.of(IntakeConstants.kPivotStatorCurrentLimitAmps))
            .withSupplyCurrentLimit(Amps.of(IntakeConstants.kPivotSupplyCurrentLimitAmps))
            // Sim only: start stowed, with a rough guess at the intake's size.
            .withSimStartingPosition(Rotations.of(IntakeConstants.kPivotUpRot))
            .withMomentOfInertia(Inches.of(12), Pounds.of(8))
            .withTelemetry("IntakePivotMotor", TelemetryVerbosity.HIGH);

    SmartMotorController motor =
        new TalonFXWrapper(
            KrakenX44.create(IntakeConstants.kPivotMotorId, Constants.kUpperCanBus),
            DCMotor.getKrakenX44(1),
            motorConfig);

    PivotConfig pivotConfig =
        new PivotConfig()
            // Sim only: where the simulated intake physically stops. Up is the stow hard stop.
            .withHardLimits(
                Rotations.of(IntakeConstants.kPivotStowStopRot),
                Rotations.of(IntakeConstants.kPivotSoftLimitDownRot + 0.01))
            .withTelemetry("IntakePivot", TelemetryVerbosity.HIGH);

    m_pivot = new Pivot(pivotConfig, motor);
    m_motor = motor;
    m_encoder = encoder;

    // The TalonFX closes the loop on the CANcoder's Position, a multi-turn counter that can sit a
    // whole rotation away from the absolute reading (up read -0.705 Position, 0.294 absolute).
    // YAMS doesn't line them up, so the pivot aimed a rotation past its target and drove into the
    // stop. Set Position to the absolute reading, now in [0, 1), before anything moves.
    if (RobotBase.isReal()) {
      seedEncoderFromAbsolute();
    }

    // The simulated pivot starts at 0, outside its travel. Move the simulated shaft to up; the
    // simulated CANcoder follows it. Setting the encoder position as well would count it twice.
    if (RobotBase.isSimulation()) {
      motor
          .getSimSupplier()
          .ifPresent(sim -> sim.setMechanismPosition(Rotations.of(IntakeConstants.kPivotUpRot)));
    }
  }

  private void seedEncoderFromAbsolute() {
    // Two fresh frames, so the reading reflects the [0, 1) range YAMS just applied.
    var absolute = m_encoder.getAbsolutePosition();
    absolute.waitForUpdate(0.1);
    absolute.waitForUpdate(0.1);
    if (!absolute.getStatus().isOK()) {
      DriverStation.reportError(
          "IntakePivot: CANcoder " + IntakeConstants.kPivotEncoderId
              + " absolute position unreadable (" + absolute.getStatus() + "); pivot not seeded",
          false);
      return;
    }
    double rot = absolute.getValueAsDouble();
    m_encoder.setPosition(rot, 0.1);
    if (rot < IntakeConstants.kPivotSoftLimitUpRot - 0.05
        || rot > IntakeConstants.kPivotSoftLimitDownRot + 0.05) {
      DriverStation.reportWarning(
          "IntakePivot: CANcoder reads " + rot + ", outside up " + IntakeConstants.kPivotUpRot
              + " to down " + IntakeConstants.kPivotDownRot + ". Check the encoder before enabling.",
          false);
    }
  }

  /**
   * Moves the intake up and keeps it pressed against the stow hard stop. Use as the default
   * command.
   *
   * <p>The motion profile brings it to just short of the stop, then a small constant push toward
   * up takes over instead of PID. Pressed against the stop, the gearbox play stays taken up on one
   * side, so the pivot can't hunt back and forth and the belt doesn't get shock-loaded. If the
   * intake gets knocked well off the stop, the profile runs again to bring it back.
   */
  public Command up() {
    Command profileUp =
        m_pivot
            .setAngle(Rotations.of(IntakeConstants.kPivotUpRot))
            .until(this::isAtStop)
            // Backstop: never let the PID push for longer than a full move takes.
            .withTimeout(IntakeConstants.kPivotUpTimeoutSeconds)
            .beforeStarting(
                () -> {
                  m_holdingStow = false;
                  m_stalledNearTop.calculate(false);
                });
    Command pushIntoStop =
        run(() -> m_motor.setVoltage(Volts.of(-IntakeConstants.kPivotHoldVolts)))
            .beforeStarting(
                () -> {
                  m_holdingStow = true;
                  m_holdStartRot = rot();
                })
            .until(this::isKnockedOffStop)
            .finallyDo(() -> m_holdingStow = false);
    return profileUp.andThen(pushIntoStop).repeatedly().withName("Pivot up");
  }

  /**
   * True once the intake is at the stop: either the profile has it within reach of the stop, or it
   * has stopped moving near the top. The second catches a stop that sits short of
   * kPivotStowStopRot. There the profile could never reach its target, and the PID would keep
   * pushing harder into the stop, stalling the motor.
   */
  private boolean isAtStop() {
    boolean nearTarget = rot() <= IntakeConstants.kPivotUpRot + IntakeConstants.kPivotHoldEngageRot;
    boolean stalledNearTop =
        m_stalledNearTop.calculate(
            rot() <= IntakeConstants.kPivotStowStopRot + IntakeConstants.kPivotStopSearchRot
                && Math.abs(m_motor.getMechanismVelocity().in(RotationsPerSecond))
                    < IntakeConstants.kPivotStoppedRps);
    return nearTarget || stalledNearTop;
  }

  /**
   * True if the intake has been knocked well off where it settled against the stop, so the small
   * push shouldn't be trusted to bring it back. Measured from where it settled, not from
   * kPivotStowStopRot, so a stop that reads differently can't make it flip between the two.
   */
  private boolean isKnockedOffStop() {
    return rot() > m_holdStartRot + IntakeConstants.kPivotHoldReleaseRot;
  }

  /** True while the intake is being pushed into the stow stop. */
  public boolean isHoldingStow() {
    return m_holdingStow;
  }

  private double rot() {
    return getAngle().in(Rotations);
  }

  /** Moves the intake down and holds it there while running. */
  public Command down() {
    return m_pivot.setAngle(Rotations.of(IntakeConstants.kPivotDownRot)).withName("Pivot down");
  }

  /** Pivot position in CANcoder rotations. Higher is further down. */
  public Angle getAngle() {
    return m_pivot.getAngle();
  }

  @Override
  public void periodic() {
    m_pivot.updateTelemetry();
    SmartDashboard.putNumber("IntakePivot/positionRot", getAngle().in(Rotations));
    SmartDashboard.putBoolean("IntakePivot/holdingStow", m_holdingStow);
    // Where the stop actually is, as the CANcoder reads it: put this in kPivotStowStopRot.
    SmartDashboard.putNumber("IntakePivot/holdStartRot", m_holdStartRot);
    SmartDashboard.putNumber("IntakePivot/statorAmps", m_motor.getStatorCurrent().in(Amps));
    // Should match positionRot. If they differ, the pivot is aiming at the wrong place.
    SmartDashboard.putNumber(
        "IntakePivot/absoluteRot", m_encoder.getAbsolutePosition().getValueAsDouble());
  }

  @Override
  public void simulationPeriodic() {
    m_pivot.simIterate();
  }
}
