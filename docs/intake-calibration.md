# Intake calibration

Everything the intake code needs from the real robot. All values live in `Constants.IntakeConstants`.

## Hardware facts

| Item | Value |
|---|---|
| Pivot motor | Kraken X44, CAN 55 |
| Pivot gearing | 5:1 → 5:1 → 3:1 → 20:24 = 62.5:1 (90:1 if the last stage is a 20T gear driving a 24T gear) |
| Pivot load | 7 lb at 12 in (estimated) |
| Pivot speed | 45 deg/s, max 3 V (`kPivotMaxVelocityDps`, `kPivotMaxVolts`) |
| Roller motor | Kraken X60, CAN 53 |
| Roller gearing | 3:1 → 3:1 → 1:2 = 4.5:1 |
| Roller diameter | 2 in (placeholder, only used by sim) |

The CANcoder (ID 43) is assumed to be on the pivot axle, turning 1:1 with the intake. If it's geared, say so.

The pivot doesn't need Phoenix Pro: the roboRIO reads the CANcoder and sends the TalonFX a plain voltage.

## On the robot, in order

**Do step 1 in Tuner X with robot code disabled.** As soon as the robot is enabled, the intake drives to its stowed angle. If the motor direction is backwards, it drives the wrong way and pushes into a hard stop until the current limit.

1. **Directions** (robot on blocks, intake clear). In Phoenix Tuner X, apply small positive voltage to the pivot motor. If the intake goes down, flip `kPivotMotorInverted`. Then, rotating the intake up by hand, the CANcoder position should increase. If it doesn't, set the CANcoder's direction in Tuner X (the code doesn't set it).
2. **Zero.** Done in Tuner X: the CANcoder reads -0.2 rotations at the stowed position and -0.419 rotations down (the intake's physical top is 0). The zero is stored on the CANcoder; the code never writes it. If the CANcoder is re-zeroed or replaced, re-measure both and update `kPivotStowedDeg` / `kPivotDeployedDeg`.
3. **Angles.** Done: up = -72°, down = -150.8°. Soft limits are 2° past each.
4. **Roller direction.** Hold right trigger. If the roller spits pieces out, flip `kRollerMotorInverted`.
5. **Tune.** Raise `kPivotP` until the pivot reaches its target quickly without bouncing. The roller runs at full power (`kRollerIntakeVolts` = 12 V, 80 A limit); if pieces still come in slowly, check `IntakeRoller/measuredRps` and the roller gearing.

## Controls

- Hold **right trigger**: intake drops and the roller pulls in. Release: intake stows, roller stops.
- Hold **left trigger**: roller spits out; the intake stays where it is. Releasing it while still holding right trigger goes back to intaking.
