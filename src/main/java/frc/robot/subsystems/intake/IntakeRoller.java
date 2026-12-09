package frc.robot.subsystems.intake;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Pounds;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.IntakeConstants;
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
 * The intake roller that pulls game pieces in. The TalonFX holds a set speed with its own velocity
 * loop, so the roller runs the same speed as the battery drains.
 */
public class IntakeRoller extends SubsystemBase {
  private final FlyWheel m_roller;

  public IntakeRoller() {
    DCMotor gearbox = DCMotor.getKrakenX60(1);
    MechanismGearing gearing =
        new MechanismGearing(GearBox.fromStages(IntakeConstants.kRollerGearStages));

    // YAMS has no setting for the supply limit's lower step, so set it on the base config.
    TalonFXConfiguration talonConfig = new TalonFXConfiguration();
    talonConfig.CurrentLimits.SupplyCurrentLimit = IntakeConstants.kRollerSupplyCurrentLimitAmps;
    talonConfig.CurrentLimits.SupplyCurrentLowerLimit =
        IntakeConstants.kRollerSupplyCurrentLowerLimitAmps;
    talonConfig.CurrentLimits.SupplyCurrentLowerTime =
        IntakeConstants.kRollerSupplyCurrentLowerTimeSec;
    talonConfig.CurrentLimits.SupplyCurrentLimitEnable = true;

    SmartMotorControllerConfig motorConfig =
        new SmartMotorControllerConfig(this)
            .withVendorConfig(talonConfig)
            .withControlMode(ControlMode.CLOSED_LOOP)
            .withClosedLoopController(IntakeConstants.kRollerKp, 0, 0)
            .withFeedforward(
                new SimpleMotorFeedforward(IntakeConstants.kRollerKs, IntakeConstants.kRollerKv))
            .withGearing(gearing)
            .withMotorInverted(IntakeConstants.kRollerMotorInverted)
            // Coast so a game piece isn't clamped when the roller stops.
            .withIdleMode(MotorMode.COAST)
            .withStatorCurrentLimit(Amps.of(IntakeConstants.kRollerCurrentLimitAmps))
            // Sim only: a light roller tube.
            .withMomentOfInertia(Inches.of(IntakeConstants.kRollerDiameterIn / 2), Pounds.of(1))
            .withTelemetry("IntakeRollerMotor", TelemetryVerbosity.HIGH);

    SmartMotorController motor =
        new TalonFXWrapper(
            new TalonFX(IntakeConstants.kRollerMotorId, Constants.kUpperCanBus),
            gearbox,
            motorConfig);

    FlyWheelConfig rollerConfig =
        new FlyWheelConfig()
            .withDiameter(Inches.of(IntakeConstants.kRollerDiameterIn))
            .withTelemetry("IntakeRoller", TelemetryVerbosity.HIGH);

    m_roller = new FlyWheel(rollerConfig, motor);
  }

  /** Spins the roller at the intake speed to pull game pieces in while held. */
  public Command intake() {
    return m_roller.run(RPM.of(IntakeConstants.kRollerIntakeRpm)).withName("Intake");
  }

  /** Spins the roller backward at the eject speed to spit game pieces out while held. */
  public Command eject() {
    return m_roller.run(RPM.of(IntakeConstants.kRollerEjectRpm)).withName("Eject");
  }

  /** Stops the roller and lets it coast. */
  public Command stop() {
    return m_roller.setVoltage(Volts.zero()).withName("Stop roller");
  }

  /** Roller speed. Positive pulls game pieces in. */
  public AngularVelocity getSpeed() {
    return m_roller.getSpeed();
  }

  @Override
  public void periodic() {
    m_roller.updateTelemetry();
    SmartDashboard.putNumber("IntakeRoller/measuredRps", getSpeed().in(RotationsPerSecond));
    SmartDashboard.putNumber("IntakeRoller/measuredRpm", getSpeed().in(RPM));
  }

  @Override
  public void simulationPeriodic() {
    m_roller.simIterate();
  }
}
