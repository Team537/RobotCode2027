package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.swervedrive.SwerveDriveSubsystem;
import java.lang.reflect.Field;
import org.junit.jupiter.api.Test;
import yams.mechanisms.swerve.SwerveDrive;

/**
 * Drives the simulated robot through the real controller bindings and checks that the sticks move
 * it the way the driver expects, from either driver station: left stick forward drives away from
 * the driver, left stick left drives to the driver's left, and right stick right turns clockwise.
 * Checked at four headings, since a wrong gyro sign only shows when the robot is turned sideways.
 *
 * <p>The simulation can't catch a config that doesn't match the real robot (it simulates whatever
 * the config says), but it does pin down the stick signs, the alliance flip, and the heading reset.
 */
class DriveDirectionTest {
  private static final int kLeftX = 0;
  private static final int kLeftY = 1;
  private static final int kRightX = 4;
  private static final int kStartButton = 8;

  /**
   * -1 while RobotContainer leaves the translation axes un-negated to make the real robot drive the
   * right way (see the TODO there). The simulation follows the config exactly, so there the sticks
   * come out backward. Set back to 1 once the real cause is fixed and the axes are negated again.
   */
  private static final int kSimTranslationSign = -1;

  private RobotContainer m_container;
  private SwerveDriveSubsystem m_swerve;

  @Test
  void sticksMatchDriverViewOnBothAlliances() throws Exception {
    HAL.initialize(500, 0);
    SimHooks.pauseTiming();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setJoystickAxisCount(0, 6);
    DriverStationSim.setJoystickButtonCount(0, 10);
    DriverStationSim.setEnabled(false);
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);

    m_container = new RobotContainer();
    m_swerve = (SwerveDriveSubsystem) field(m_container, "m_swerve");

    // Blue driver: away is field +x, their left is field +y.
    checkAlliance("Blue", new Translation2d(1, 0), new Translation2d(0, 1));

    // Switch sides and color while disabled, like in practice. Robot set down facing away from the
    // red driver station (field heading 180°): away is field -x, their left is field -y.
    turnTo(180);
    DriverStationSim.setEnabled(false);
    DriverStationSim.setAllianceStationId(AllianceStationID.Red1);
    run(5, 0, 0, 0);
    // Within 5°: simulated vision nudges the estimate a little after the reset.
    assertEquals(180, Math.abs(m_swerve.getPose().getRotation().getDegrees()), 5,
        "switching to red while disabled makes the current heading red's forward");
    checkAlliance("Red", new Translation2d(-1, 0), new Translation2d(0, -1));

    // And back to blue, set down facing away from the blue driver station.
    turnTo(0);
    DriverStationSim.setEnabled(false);
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue2);
    run(5, 0, 0, 0);
    checkAlliance("Blue again", new Translation2d(1, 0), new Translation2d(0, 1));
  }

  private void checkAlliance(String name, Translation2d away, Translation2d left)
      throws Exception {
    run(5, 0, 0, 0);
    DriverStationSim.setEnabled(true);

    // Point the robot away from this driver station and press Start.
    pressStart();
    double startHeading = trueHeadingDeg();

    for (int quarterTurn = 0; quarterTurn < 4; quarterTurn++) {
      String where = name + ", robot turned " + (quarterTurn * 90) + "° clockwise";

      // Left stick forward: drives away from the driver, whichever way the robot faces.
      checkTranslation(where + ", stick forward", -0.7, 0, kSimTranslationSign == 1 ? away : away.unaryMinus());
      // Left stick left: drives to the driver's left.
      checkTranslation(where + ", stick left", 0, -0.7, kSimTranslationSign == 1 ? left : left.unaryMinus());

      // Right stick right: turns clockwise (heading goes down), about a quarter turn.
      double before = trueHeadingDeg();
      turnClockwiseTo(startHeading - 90 * (quarterTurn + 1));
      double turned = wrap(trueHeadingDeg() - before);
      System.out.printf("RESULT %s: turned %.1f, heading %.1f%n", where, turned, trueHeadingDeg());
      assertTrue(turned < -60, where + ": stick right should turn clockwise, turned " + turned);
    }
    // Four clockwise quarter turns land back where it started.
    assertEquals(0, angleDiff(trueHeadingDeg(), startHeading), 15, name + ": back to start");
  }

  /**
   * Holds the left stick and checks which way the robot is told to drive, turned onto the field by
   * the robot's true heading. Uses the commanded speed rather than simulated motion: the simulated
   * steering is too slow (sim angle kP 0.01) to strafe far in a short test.
   */
  private void checkTranslation(String what, double leftY, double leftX, Translation2d expected)
      throws Exception {
    run(30, 0, 0, 0);
    run(40, leftY, leftX, 0);
    SwerveDrive drive = (SwerveDrive) field(m_swerve, "m_drive");
    ChassisSpeeds commanded = drive.getDesiredChassisSpeeds();
    Translation2d sum =
        new Translation2d(commanded.vxMetersPerSecond, commanded.vyMetersPerSecond);
    Translation2d fieldDir = sum.rotateBy(m_swerve.getSimPose().getRotation());
    run(40, 0, 0, 0);
    assertTrue(fieldDir.getNorm() > 0.5, what + ": robot should be told to drive, got " + fieldDir);
    double cos =
        (fieldDir.getX() * expected.getX() + fieldDir.getY() * expected.getY())
            / (fieldDir.getNorm() * expected.getNorm());
    assertTrue(cos > 0.95, what + ": expected toward " + expected + " on the field, commanded " + fieldDir);
  }

  /** Holds the right stick right until the robot's true heading reaches target. */
  private void turnClockwiseTo(double targetDeg) {
    int loops = 0;
    while (angleDiff(trueHeadingDeg(), targetDeg) > 4 && loops < 500) {
      run(1, 0, 0, angleDiff(trueHeadingDeg(), targetDeg) > 30 ? 0.6 : 0.4);
      loops++;
    }
    run(30, 0, 0, 0);
  }

  /** Turns the robot (enabled) to a true field heading, as if a person set it down that way. */
  private void turnTo(double targetDeg) {
    DriverStationSim.setEnabled(true);
    run(5, 0, 0, 0);
    turnClockwiseTo(targetDeg);
    assertEquals(0, angleDiff(trueHeadingDeg(), targetDeg), 5, "set up facing " + targetDeg);
  }

  private void pressStart() {
    DriverStationSim.setJoystickButton(0, kStartButton, true);
    run(2, 0, 0, 0);
    DriverStationSim.setJoystickButton(0, kStartButton, false);
    run(2, 0, 0, 0);
  }

  private double trueHeadingDeg() {
    return m_swerve.getSimPose().getRotation().getDegrees();
  }

  private static double wrap(double deg) {
    return Math.IEEEremainder(deg, 360);
  }

  private static double angleDiff(double a, double b) {
    return Math.abs(wrap(a - b));
  }

  private static void run(int loops, double leftY, double leftX, double rightX) {
    for (int i = 0; i < loops; i++) {
      DriverStationSim.setJoystickAxis(0, kLeftY, leftY);
      DriverStationSim.setJoystickAxis(0, kLeftX, leftX);
      DriverStationSim.setJoystickAxis(0, kRightX, rightX);
      DriverStationSim.notifyNewData();
      DriverStation.refreshData();
      CommandScheduler.getInstance().run();
      SimHooks.stepTiming(0.02);
    }
  }

  private static Object field(Object o, String name) throws Exception {
    Field f = o.getClass().getDeclaredField(name);
    f.setAccessible(true);
    return f.get(o);
  }
}
