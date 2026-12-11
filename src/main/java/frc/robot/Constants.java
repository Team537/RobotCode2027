// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.CANBus;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
  /**
   * The CANivore loop. The four drive Krakens, the steer SPARK MAXes and the Pigeon stay on the
   * roboRIO bus (canbus "" in the swerve JSON); every other CTRE device is on this one. The name
   * must match the CANivore's name in Phoenix Tuner X.
   */
  public static final CANBus kUpperCanBus = new CANBus("Upper");

  public static class OperatorConstants {
    public static final int kDriverControllerPort = 0;
    /** Second controller: turret on the bumpers. */
    public static final int kOperatorControllerPort = 1;
    // Stick values smaller than this are treated as zero so the robot doesn't creep.
    public static final double kDriveDeadband = 0.10;

    // Fractions of max speed at full stick. Applied after input cubing, so full stick gives
    // exactly this fraction.
    /** Normal rotation, so full stick isn't the fastest possible spin. */
    public static final double kRotationScale = 0.8;
    /** Precision mode (hold left bumper). */
    public static final double kPrecisionTranslationScale = 0.3;
    public static final double kPrecisionRotationScale = 0.4;
  }

  public static class DriveConstants {
    /** Kraken X60 free speed (6000 rpm, no FOC) through 4.71:1 onto a 3 in wheel. */
    public static final double kMaxModuleSpeedMps = 5.08;

    /**
     * Top speed the chassis is allowed to request. 85% of free speed is a safe start; replace with
     * the measured plateau from the max-speed test, and keep PathPlanner's maxDriveSpeed in sync.
     */
    public static final double kMaxChassisSpeedMps = 4.3;

    public static final double kMaxAngularSpeedDps = 540.0;

    // Acceleration limits for driver control. Starting points; tune with the driver by raising
    // until wheels slip, the battery browns out, the robot rocks, or the driver is happy.
    /** Speed-up limit, m/s². */
    public static final double kMaxLinearAccel = 6.0;
    /** Slow-down limit, m/s². Keep at or above kMaxLinearAccel so the robot can always stop. */
    public static final double kMaxLinearDecel = 8.0;
    /** Rotation rate change limit, rad/s². */
    public static final double kMaxAngularAccel = 25.0;
    /** Gentler speed-up limit while carrying a fragile game piece (hold right bumper), m/s². */
    public static final double kFragileLinearAccel = 1.5;

    /** Module speed below which a wheel holds its current angle rather than steering, m/s. */
    public static final double kModuleMinSpeedMps = 0.05;

    // X-lock only engages below these speeds; above them it brakes first.
    public static final double kLockMaxLinearSpeedMps = 0.3;
    public static final double kLockMaxAngularSpeedRadPerSec = 0.5;
    /**
     * Longest the X-lock will spend braking before locking anyway. Stopping from full speed at
     * kMaxLinearDecel takes about 1.1 s.
     */
    public static final double kLockBrakeTimeoutSeconds = 1.5;
  }

  /**
   * Intake: a roller that pulls game pieces in, on a pivot that lowers it to the floor. Values
   * marked TODO are placeholders until the mechanism is measured.
   */
  public static class IntakeConstants {
    // CAN IDs, all on kUpperCanBus. Swerve (2-9) and the Pigeon (42) are on the roboRIO bus.
    /** Kraken X60. */
    public static final int kRollerMotorId = 53;

    // Roller.
    /**
     * Gear stages from motor to roller, each "in:out". 2:1 overall: about 50 rotations/s (3000 rpm)
     * at the roller unloaded at 12 V.
     */
    public static final String[] kRollerGearStages = {"2:1"};
    /** TODO: roller diameter in inches. */
    public static final double kRollerDiameterIn = 2.0;
    /** Flip if positive speed spits game pieces out. false ran the roller backward on X. */
    public static final boolean kRollerMotorInverted = true;
    /**
     * Stator limit, set to the Kraken's default maximum. The supply limits below are what keep the
     * breaker safe; this only stops the motor itself from overheating.
     */
    public static final double kRollerCurrentLimitAmps = 120.0;
    /**
     * Battery-side limits, for the 40 A breaker: a flat 40 A, since the initial limit and the lower
     * step are both 40. Battery current is motor current times the fraction of 12 V applied, so
     * gripping a stalled game piece at 120 A draws only about 25 A and is never limited. Spin-up
     * and a game piece dragging the roller at part speed are held to 40 A. These limits only cap
     * torque; they don't change top speed, which the gearing sets.
     */
    public static final double kRollerSupplyCurrentLimitAmps = 40.0;
    public static final double kRollerSupplyCurrentLowerLimitAmps = 40.0;
    public static final double kRollerSupplyCurrentLowerTimeSec = 1.0;
    /**
     * Roller speed at the output shaft while intaking and while ejecting, held by the TalonFX's
     * velocity loop. The gearing allows 3000 rpm: intake at 1800 leaves about 5 V to push through a
     * game piece, eject at 2500 about 2 V.
     */
    public static final double kRollerIntakeRpm = 1310.0; // 1170 + 12%
    public static final double kRollerEjectRpm = -2500.0;
    /**
     * Velocity loop gains, in volts per roller rotation/s. kV is 12 V over the 50 rotations/s free
     * speed. kS and kP are starting points: tune kS until the roller just starts to turn, then
     * raise kP if it sags under load.
     */
    public static final double kRollerKs = 0.1;
    public static final double kRollerKv = 0.24;
    public static final double kRollerKp = 0.1;

    // Pivot: swings the intake between up (stowed) and down (intaking).
    /** Kraken X44. */
    public static final int kPivotMotorId = 55;
    /** CANcoder on the pivot shaft, read 1:1 with the pivot. */
    public static final int kPivotEncoderId = 43;
    /**
     * Gear stages from motor to pivot, each "in:out": 5:1, 5:1, 3:1, then a 24-tooth gear driving a
     * 36-tooth one. 112.5:1 overall, about 1.15 rotations/s at the pivot unloaded at 12 V.
     */
    public static final String[] kPivotGearStages = {"5:1", "5:1", "3:1", "36:24"};
    /**
     * Positive is down, the way the CANcoder counts (counterclockwise positive). The motor turns up
     * on positive output, so it's inverted to match. (Both early robot runs went wrong because the
     * CANcoder's Position was a rotation off its absolute reading, not because of this; see
     * IntakePivot.seedEncoderFromAbsolute.)
     */
    public static final boolean kPivotMotorInverted = true;
    /**
     * Pivot positions, in CANcoder rotations. The CANcoder reads in [0, 1) so the travel between
     * them never crosses its wrap point: up was measured at -0.705 relative and 0.294 absolute, down
     * at -0.43 (0.57 in this range). About 0.276 rotations, or 99 degrees, apart.
     *
     * <p>Up is a hard stop. kPivotStowStopRot is where the CANcoder reads with the intake pushed
     * against it. TODO: re-measure in Tuner once the hard stop is back on; 0.294 is the old up.
     */
    public static final double kPivotStowStopRot = 0.294;
    /**
     * Where the motion profile takes the intake on the way up: about 5° short of the stop. From
     * there a small push (kPivotHoldVolts) closes the gap and keeps it pressed against the stop,
     * so the gearbox play stays taken up and nothing hunts.
     */
    public static final double kPivotUpRot = kPivotStowStopRot + 0.015;
    public static final double kPivotDownRot = 0.57;
    /**
     * Voltage that pushes the intake into the stow stop once it's up, toward up. About 10 A stalled
     * on the X44 (roughly 15 N·m at the pivot), with no PID. Raise it if the intake sags off the
     * stop; lower it if the motor gets warm.
     */
    public static final double kPivotHoldVolts = 0.35;
    /**
     * Also start pushing if the pivot sits still (under kPivotStoppedRps for kPivotStoppedSeconds)
     * anywhere within this of the stop (about 36°). Catches a stop that reads short of
     * kPivotStowStopRot, where the PID would otherwise stall the motor pushing into it.
     */
    public static final double kPivotStopSearchRot = 0.10;
    public static final double kPivotStoppedRps = 0.01;
    public static final double kPivotStoppedSeconds = 0.25;
    /** Longest the profile runs on the way up before the push takes over regardless. */
    public static final double kPivotUpTimeoutSeconds = 3.0;
    /** Start pushing once the intake is within this of the profile's up target (about 7°). */
    public static final double kPivotHoldEngageRot = 0.02;
    /**
     * If something knocks the intake this far off the stop while it's holding (about 22°), run the
     * profile back up instead of relying on the small push.
     */
    public static final double kPivotHoldReleaseRot = 0.06;
    /**
     * Soft limits: the motor won't drive past these. Up is well beyond the stop (about 11°) so the
     * soft limit can't stop the hold short of it; down is a little beyond down.
     */
    public static final double kPivotSoftLimitUpRot = kPivotStowStopRot - 0.03;
    public static final double kPivotSoftLimitDownRot = 0.58;
    /**
     * Motion profile, rotations/s and rotations/s²: up to down in about 2.3 s (cruise 0.18, about
     * 0.7 s each to speed up and slow down, so it eases in and out). Time is roughly 0.276 / cruise
     * + cruise / accel.
     */
    public static final double kPivotCruiseRps = 0.18;
    public static final double kPivotAccelRpsPerSec = 0.25;
    /**
     * Position loop gains, in volts per pivot rotation (kP) and per rotation/s (kV). kV is 12 V over
     * the 1.15 rotations/s free speed, and does most of the work while moving.
     *
     * <p>kP is kept soft because of the ~20° of play in the gearbox: a stiff kP sees the intake
     * drop through the play on the way down and slams back, jerking the belt. 15 gives about 0.3 V
     * per 7° of error, against 1.2 V at the old 40. Raise it if the intake stops short of down or
     * sags there; lower it if it still jerks.
     */
    public static final double kPivotKs = 0.1;
    public static final double kPivotKv = 10.4;
    public static final double kPivotKp = 15.0;
    /**
     * Current limits. Stator stays at 40 A: at 20 A the pivot couldn't follow the 2 s profile (in
     * sim it lost control and overshot down). Supply at 20 A keeps the draw off the breaker.
     */
    public static final double kPivotStatorCurrentLimitAmps = 40.0;
    public static final double kPivotSupplyCurrentLimitAmps = 20.0;
  }

  /**
   * Shooter: two Kraken X44s on one shaft, on the Upper CANivore. The lead runs a velocity loop and
   * the follower copies its output. (CAN ID 8 is also the back-right drive motor, but that one is on
   * the roboRIO bus, so they don't clash.)
   */
  public static class ShooterConstants {
    public static final int kLeadMotorId = 8;
    public static final int kFollowerMotorId = 52;
    /** Lead is counterclockwise positive, as set in Phoenix Tuner. */
    public static final boolean kLeadMotorInverted = false;
    /**
     * The follower is clockwise positive in Phoenix Tuner, the opposite of the lead, so it follows
     * opposed: commanding the lead negative spins both negative in their own directions. (A
     * follower ignores its own invert setting; this is what sets its direction.)
     */
    public static final boolean kFollowerOpposesLead = true;
    /** Motor to shaft. TODO: set the real ratio; 1:1 assumed, so speeds are motor rpm. */
    public static final String[] kGearStages = {"1:1"};
    /**
     * Shooter speed while X is held with neither operator trigger pressed. Negative is the shooting
     * direction (both motors checked at 100 rpm on the robot).
     */
    public static final double kShootRpm = -3000.0;
    /**
     * Shooter speed with both operator triggers fully pressed. One trigger fully pressed is halfway
     * between this and kShootRpm. Kept below the X44's ~7500 rpm free speed so the wheel can
     * actually reach it under load and the kicker still starts on time.
     */
    public static final double kMaxShootRpm = -6000.0;
    /** Close enough to kShootRpm to start the kicker. */
    public static final double kAtSpeedToleranceRpm = 50.0;
    /** How long the shooter must stay at speed before the kicker starts. */
    public static final double kAtSpeedSettleSeconds = 0.2;
    /** Start the kicker after this long even if the shooter never reads at speed. */
    public static final double kKickerMaxWaitSeconds = 1.5;
    /**
     * Velocity loop gains, in volts per rotation/s. kV is 12 V over the X44's ~125 rotations/s free
     * speed. kS is the push to overcome friction: 0.1 V did not turn the shaft at 10 rpm.
     */
    public static final double kKs = 0.2;
    public static final double kKv = 0.096;
    public static final double kKp = 0.3;
    public static final double kStatorCurrentLimitAmps = 60.0;
    public static final double kSupplyCurrentLimitAmps = 40.0;
  }

  /** Kicker: one Kraken X44 on the Upper CANivore that feeds game pieces into the shooter. */
  public static class KickerConstants {
    public static final int kMotorId = 58;
    /** Clockwise positive: counterclockwise ran the kicker backward on the robot. */
    public static final boolean kMotorInverted = true;
    /** Fraction of full output while feeding. */
    public static final double kFeedDutyCycle = 0.85;
    public static final double kStatorCurrentLimitAmps = 40.0;
    public static final double kSupplyCurrentLimitAmps = 30.0;
    /** Fraction of full output while reversing (left trigger), backward. */
    public static final double kReverseDutyCycle = -1.0;
    /** Stator current limit while reversing, to push a jammed game piece back out. */
    public static final double kReverseStatorCurrentLimitAmps = 80.0;
    /** How far the left trigger must be pulled to count as pressed, 0 to 1. */
    public static final double kReverseTriggerThreshold = 0.5;
  }

  /** Turret: one Kraken X44 on the Upper CANivore, zeroed wherever it sits at startup. */
  public static class TurretConstants {
    public static final int kMotorId = 56;
    /**
     * Positive is counterclockwise seen from above. false turned it the wrong way on the robot.
     */
    public static final boolean kMotorInverted = true;
    /** Motor rotations per turret rotation: 5:1, then 24:200 (8.33:1), so 41.67:1 overall. */
    public static final double kGearRatio = 5.0 * (200.0 / 24.0);
    /**
     * Farthest counterclockwise from the startup zero, degrees. Zero should be robot-forward: the
     * stick aims relative to the field by assuming it is.
     */
    public static final double kMaxCcwDeg = 135.0;
    /** Farthest clockwise from the startup zero, degrees (negative = clockwise). */
    public static final double kMaxCwDeg = -225.0;
    /**
     * Where the turret parks with the stick idle: halfway between the endpoints, opposite the
     * direction they both point, so any heading the stick asks for next is at most half a turn away.
     */
    public static final double kIdleDeg = (kMaxCcwDeg + kMaxCwDeg) / 2.0;
    /** The hardware soft limits sit this far past the endpoints, as a backstop. */
    public static final double kSoftLimitMarginDeg = 3.0;
    /**
     * Near the endpoints, stay on the current side up to this far past the end before swinging a
     * full turn around, so a stick wobbling right at the endpoint direction doesn't flip it back
     * and forth. Must be less than kSoftLimitMarginDeg.
     */
    public static final double kEndpointHysteresisDeg = 2.0;
    /** Fastest the turret turns, at the turret: 135 deg/s, so a full flip takes about 3 s. */
    public static final double kMaxDegPerSec = 135.0;
    public static final double kAccelDegPerSec2 = 360.0;
    /** How far the operator's right stick must be pushed (0 to 1) before it aims the turret. */
    public static final double kStickDeadband = 0.3;
    /**
     * Added to every aim, degrees, counterclockwise positive. -90 because the turret pointed 90 deg
     * counterclockwise of the stick on the robot. If aim is off by a different fixed amount,
     * adjust this.
     */
    public static final double kAimOffsetDeg = -90.0;
    /**
     * Position loop gains, in volts per turret rotation (kP, kD) and per turret rotation/s (kS,
     * kV). kV is 12 V over the turret's free speed (X44 ~125 motor rotations/s / 41.67 = 3 turret
     * rotations/s). kP 40 gives about 1.1 V for 10 degrees of error. Starting points: raise kP if it
     * lags or doesn't settle, lower it (or add kD) if it buzzes or oscillates.
     */
    public static final double kKs = 0.25;
    public static final double kKv = 4.0;
    public static final double kKp = 40.0;
    public static final double kKd = 0.0;
    public static final double kStatorCurrentLimitAmps = 40.0;
    public static final double kSupplyCurrentLimitAmps = 30.0;
  }

  public static class VisionConstants {
    /**
     * AprilTag layout. Must match the layout selected in PhotonVision's settings, and the event's
     * field (Welded or AndyMark). A mismatch is the most common vision failure.
     */
    public static final AprilTagFields kFieldLayout = AprilTagFields.k2026RebuiltWelded;

    // Camera names must match the names set in the PhotonVision web UI.
    public static final String kFrontLeftName = "front-left";
    public static final String kFrontRightName = "front-right";

    // Robot center (on the floor) to camera. +x forward, +y left, +z up. Negative pitch tilts the
    // camera up; positive yaw turns it left.
    //
    // x/y: camera centers are 5 in from the front and 5 in from the sides of the 20 in frame,
    // so 5 in forward and 5 in left/right of center (measured).
    // Yaw: the cameras cross, each angled ~23 deg toward the opposite side, estimated from a
    // top-down photo. Re-measure with a protractor.
    // z: lens center 6 in off the floor (measured). Pitch: tilted up 20 deg.
    public static final Transform3d kRobotToFrontLeft =
        new Transform3d(
            new Translation3d(
                Units.inchesToMeters(5), Units.inchesToMeters(5), Units.inchesToMeters(6)),
            new Rotation3d(0, Units.degreesToRadians(-20), Units.degreesToRadians(-23)));
    public static final Transform3d kRobotToFrontRight =
        new Transform3d(
            new Translation3d(
                Units.inchesToMeters(5), Units.inchesToMeters(-5), Units.inchesToMeters(6)),
            new Rotation3d(0, Units.degreesToRadians(-20), Units.degreesToRadians(23)));

    // How much to trust a vision pose: standard deviations of x (m), y (m) and heading (rad).
    // Larger = trust less. Scaled up with distance to the tags. Tune from measured noise.
    public static final double[] kSingleTagStdDevs = {4, 4, 8};
    public static final double[] kMultiTagStdDevs = {0.5, 0.5, 1};

    // Rejection filters.
    /** Single-tag poses beyond this distance are too noisy to use. */
    public static final double kMaxSingleTagDistanceMeters = 4.0;
    /** PhotonVision's guidance: single-tag ambiguity above 0.2 is likely a flipped solution. */
    public static final double kMaxSingleTagAmbiguity = 0.2;
    /** Poses this far outside the field edge are rejected. */
    public static final double kFieldBorderMarginMeters = 0.5;
    /** Poses this far above or below the floor are rejected. */
    public static final double kMaxHeightErrorMeters = 0.3;
  }
}
