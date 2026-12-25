# Swerve config: Woody

YAGSL builds the drivetrain from the JSON files in `base/`. This branch's config is for Woody, on
REV MAXSwerve modules.

**Not calibrated yet. Do not enable the robot until the encoder offsets are set (see below).**

| Setting | Value | Status |
|---|---|---|
| Gyro | Pigeon 2, CAN ID 42 | Confirmed |
| Drive motors | Kraken X60 (TalonFX) | Confirmed |
| Steer motors | NEO 550 on Spark MAX | Confirmed |
| CAN IDs (drive / steer) | FL 1/2, FR 3/4, BR 5/6, BL 7/8 | Confirmed |
| CAN bus | `can_s0` for every device | Assumed |
| Absolute encoders | REV Through Bore on the steer Spark MAX, inverted | Assumed (MAXSwerve standard) |
| Gearing | 4.71:1 drive (14T pinion, 22T spur), 46.42:1 steer, 3 in wheels | Pinion confirmed; spur assumed |
| Module positions | 8 in from center on each axis (19.5 in square frame, wheels 1.75 in in from the edge per REV drawing REV-21-3005) | From measured frame |
| Current limits (stator) | 40 A drive, 20 A steer | Starting point |
| PID | Drive P 0.2, steer P 25 | Starting point; tune |
| Encoder offsets | 0 on all modules | **Placeholder; must be measured** |

Keep the steer limit at 20 A. A stalled NEO 550 lasts minutes at 20 A but only seconds at 40 A
or more.

## Encoder offsets

YAGSL writes `absoluteEncoderOffset` to each Spark MAX when the robot code starts, and it is saved
there. That replaces the zero set with the REV calibration tool, so write down each Spark MAX's
zero offset from REV Hardware Client before the first deploy.

Offsets are in degrees, from 0 up to (not including) 360. Negative values are not valid. Each is
the encoder's reading with the wheel pointing straight forward, as if the zero offset were 0 and
the encoder were not inverted.

## When the drivetrain changes

Also update `../pathplanner/settings.json` (gearing, wheel size, module positions, max speed) and
`Constants.DriveConstants`. Mass, MOI and bumper size in the PathPlanner settings are estimates.
