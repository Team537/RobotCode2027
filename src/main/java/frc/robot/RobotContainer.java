// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants.OperatorConstants;
import frc.robot.subsystems.intake.IntakePivot;
import frc.robot.subsystems.intake.IntakeRoller;
import frc.robot.subsystems.shooter.Kicker;
import frc.robot.subsystems.shooter.Shooter;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.KickerConstants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.Constants.TurretConstants;
import edu.wpi.first.math.geometry.Rotation2d;
import java.util.Optional;
import frc.robot.subsystems.turret.Turret;
import frc.robot.subsystems.swervedrive.SwerveDriveSubsystem;
import frc.robot.subsystems.vision.Vision;
import yams.mechanisms.swerve.utility.SwerveInputStream;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
  // Replace with CommandPS4Controller or CommandJoystick if needed
  private final CommandXboxController m_driverController =
      new CommandXboxController(OperatorConstants.kDriverControllerPort);
  // Second controller: turret.
  private final CommandXboxController m_operatorController =
      new CommandXboxController(OperatorConstants.kOperatorControllerPort);

  // The robot's subsystems and commands are defined here...
  private final SwerveDriveSubsystem m_swerve = new SwerveDriveSubsystem();

  private final IntakeRoller m_intakeRoller = new IntakeRoller();

  private final IntakePivot m_intakePivot = new IntakePivot();

  private final Shooter m_shooter = new Shooter();

  private final Kicker m_kicker = new Kicker();

  private final Turret m_turret = new Turret();

  // Feeds AprilTag poses into the drivetrain's pose estimator. Runs on its own in periodic().
  @SuppressWarnings("unused")
  private final Vision m_vision = new Vision(m_swerve);

  // Rotation is negated: pushing right reads positive and should turn clockwise (negative
  // rotation). Translation is not negated, which by convention it should be (a stick pushed
  // forward or left reads negative), but on the robot negating it drove every direction backward
  // while turning was right. Field-relative and alliance-relative: forward on the stick is away
  // from your driver station on either alliance.
  // TODO: find why. Turning right but translation backward points at the drive motors or wheel
  // offsets being 180° off (deploy/swerve/base); if so, odometry and autos are backward too.
  private final SwerveInputStream m_driveStream =
      m_swerve
          .createInputStream(
              () -> m_driverController.getLeftY(),
              () -> m_driverController.getLeftX(),
              () -> -m_driverController.getRightX())
          .withDeadband(OperatorConstants.kDriveDeadband)
          // Cubing makes the first half of stick travel gentle while keeping full speed at full
          // stick. Speed scaling is done in driverSpeeds(), not with the stream's scale methods,
          // because YAMS scales *before* cubing (a 0.3 scale would become 0.3³ ≈ 3%).
          .withCubeTranslationControllerAxis()
          .withCubeRotationControllerAxis()
          .withAllianceRelativeControl();

  // Hold left bumper for slow, precise driving.
  private final Trigger m_precisionMode = m_driverController.leftBumper();

  // Hold right bumper for gentler acceleration, e.g. while carrying a fragile game piece. Replace
  // with a game-piece sensor or superstructure state once one exists.
  private final Trigger m_fragileMode = m_driverController.rightBumper();

  // Lists every auto in deploy/pathplanner/autos.
  private final SendableChooser<Command> m_autoChooser;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    m_autoChooser = AutoBuilder.buildAutoChooser();
    SmartDashboard.putData("Auto Chooser", m_autoChooser);

    // Configure the trigger bindings
    configureBindings();
  }

  /**
   * Use this method to define your trigger->command mappings. Triggers can be created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with an arbitrary
   * predicate, or via the named factories in {@link
   * edu.wpi.first.wpilibj2.command.button.CommandGenericHID}'s subclasses for {@link
   * CommandXboxController Xbox}/{@link edu.wpi.first.wpilibj2.command.button.CommandPS4Controller
   * PS4} controllers or {@link edu.wpi.first.wpilibj2.command.button.CommandJoystick Flight
   * joysticks}.
   */
  private void configureBindings() {
    // Left stick translates, right stick X rotates.
    m_swerve.setDefaultCommand(m_swerve.driveFieldOriented(this::driverSpeeds, m_fragileMode));

    // Start makes the robot's current heading "forward": point it away from your driver station
    // and press. Works on either alliance.
    m_driverController.start().onTrue(m_swerve.zeroGyro());

    // With nothing pressed the intake holds up and the roller coasts.
    m_intakePivot.setDefaultCommand(m_intakePivot.up());
    m_intakeRoller.setDefaultCommand(m_intakeRoller.stop());

    // Hold X to lower the intake and run the roller inward; release to raise it and let the
    // roller coast. Hold B (alone or with X) to run the roller backward and spit the game piece
    // out; the intake stays wherever X puts it.
    Trigger intakeHeld = m_driverController.x();
    Trigger reverseHeld = m_driverController.b();
    intakeHeld.whileTrue(m_intakePivot.down());
    intakeHeld.and(reverseHeld.negate()).whileTrue(m_intakeRoller.intake());
    reverseHeld.whileTrue(m_intakeRoller.eject());

    // X also runs the shooter: it spins up first, then once it's at speed the kicker feeds, so a
    // game piece goes straight from the intake through to the shooter. Both coast down on release.
    // Hold the left trigger to run the kicker backward at full output. It wins over X for the
    // kicker only; the intake and shooter keep doing what X asks. Let go of the trigger while still
    // holding X and the kicker goes back to feeding.
    m_shooter.setDefaultCommand(m_shooter.stop());
    m_kicker.setDefaultCommand(m_kicker.stop());
    Trigger kickerReverseHeld =
        m_driverController.leftTrigger(KickerConstants.kReverseTriggerThreshold);
    // The second controller's triggers set the speed live while X is held (operatorShooterRpm).
    intakeHeld.whileTrue(m_shooter.spin(this::operatorShooterRpm));
    intakeHeld
        .and(kickerReverseHeld.negate())
        .whileTrue(
            Commands.waitUntil(m_shooter::isAtSpeed)
                .withTimeout(ShooterConstants.kKickerMaxWaitSeconds)
                .andThen(m_kicker.feed()));
    kickerReverseHeld.whileTrue(m_kicker.reverse());

    // Second controller, right stick: point the turret that way on the field (stick up = away
    // from the driver), whichever way the robot faces. Let go and it parks at the middle of its
    // travel. The bumpers do nothing.
    m_turret.setDefaultCommand(
        m_turret.aimAtField(this::operatorAimDirection, m_swerve::getDriverHeading));
  }

  /**
   * Shooter speed from the second controller's triggers: 3000 rpm with neither pressed, rising
   * with the two trigger amounts added together, to the max speed with both fully pressed.
   */
  private double operatorShooterRpm() {
    double press =
        (m_operatorController.getLeftTriggerAxis() + m_operatorController.getRightTriggerAxis())
            / 2.0;
    return ShooterConstants.kShootRpm
        + press * (ShooterConstants.kMaxShootRpm - ShooterConstants.kShootRpm);
  }

  /**
   * Direction the second controller's right stick points, on the field (0 = stick up, left is
   * positive), or empty when it's within the deadband.
   */
  private Optional<Rotation2d> operatorAimDirection() {
    // Stick up reads negative Y and stick left reads negative X.
    double forward = -m_operatorController.getRightY();
    double left = -m_operatorController.getRightX();
    if (Math.hypot(forward, left) < TurretConstants.kStickDeadband) {
      return Optional.empty();
    }
    return Optional.of(new Rotation2d(forward, left));
  }

  /** Raw inputs for checking the robot from the dashboard. Call every loop. */
  public void publishTelemetry() {
    SmartDashboard.putNumber("Driver/rightTriggerAxis", m_driverController.getRightTriggerAxis());
    SmartDashboard.putNumber("Driver/leftTriggerAxis", m_driverController.getLeftTriggerAxis());
    SmartDashboard.putNumber("Robot/batteryVolts", RobotController.getBatteryVoltage());
  }

  /** Driver stick speeds, scaled down for normal rotation and for precision mode. */
  private ChassisSpeeds driverSpeeds() {
    ChassisSpeeds speeds = m_driveStream.get();
    boolean precise = m_precisionMode.getAsBoolean();
    double translationScale = precise ? OperatorConstants.kPrecisionTranslationScale : 1.0;
    double rotationScale =
        precise ? OperatorConstants.kPrecisionRotationScale : OperatorConstants.kRotationScale;
    return new ChassisSpeeds(
        speeds.vxMetersPerSecond * translationScale,
        speeds.vyMetersPerSecond * translationScale,
        speeds.omegaRadiansPerSecond * rotationScale);
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return m_autoChooser.getSelected();
  }
}
