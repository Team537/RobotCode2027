// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import org.wpilib.tunable.Tunables;
import org.wpilib.tunable.Selectable;
import org.wpilib.command2.Command;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.Trigger;
import frc.robot.Constants.OperatorConstants;
import frc.robot.subsystems.swervedrive.SwerveDriveSubsystem;
import yams.commands2.swerve.SwerveInputStream;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
  // Replace with CommandDualShock4Controller or CommandJoystick if needed
  private final CommandXboxController m_driverController =
      new CommandXboxController(OperatorConstants.kDriverControllerPort);

  // The robot's subsystems and commands are defined here...
  private final SwerveDriveSubsystem m_swerve = new SwerveDriveSubsystem();

  // Controller axes are negated because pushing a stick forward or left reads negative.
  private final SwerveInputStream m_driveStream =
      m_swerve
          .createInputStream(
              () -> -m_driverController.getLeftY(),
              () -> -m_driverController.getLeftX(),
              () -> -m_driverController.getRightX())
          .withDeadband(OperatorConstants.kDriveDeadband)
          .withAllianceRelativeControl();

  // Lists every auto in deploy/pathplanner/autos.
  private final Selectable<Command> m_autoChooser;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    m_autoChooser = AutoBuilder.buildAutoChooser();
    Tunables.publish("Auto Chooser", m_autoChooser);

    // Configure the trigger bindings
    configureBindings();
  }

  /**
   * Use this method to define your trigger->command mappings. Triggers can be created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with an arbitrary
   * predicate, or via the named factories in {@link
   * org.wpilib.command2.button.CommandGenericHID}'s subclasses for {@link
   * CommandXboxController Xbox}/{@link org.wpilib.command2.button.CommandDualShock4Controller
   * PS4} controllers or {@link org.wpilib.command2.button.CommandJoystick Flight
   * joysticks}.
   */
  private void configureBindings() {
    // Left stick translates, right stick X rotates.
    m_swerve.setDefaultCommand(m_swerve.driveFieldOriented(m_driveStream));

    // Start re-zeroes field-oriented forward to wherever the robot is facing.
    m_driverController.menu().onTrue(m_swerve.zeroGyro());

    // Hold X to lock the wheels in an X and resist pushing.
    m_driverController.x().whileTrue(m_swerve.lock());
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
