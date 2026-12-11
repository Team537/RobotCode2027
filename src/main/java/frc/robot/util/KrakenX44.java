package frc.robot.util;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.TalonFXSimState;
import edu.wpi.first.wpilibj.RobotBase;

/** Creates TalonFXs driving Kraken X44s. */
public final class KrakenX44 {
  private KrakenX44() {}

  /**
   * Creates a TalonFX for a Kraken X44. In simulation it also tells the simulated Talon the motor
   * is an X44: it assumes a Kraken X60 otherwise, works out the wrong current at the X44's higher
   * speeds, and trips its current limit, which made simulated mechanisms run away.
   */
  public static TalonFX create(int id, CANBus bus) {
    TalonFX talon = new TalonFX(id, bus);
    if (RobotBase.isSimulation()) {
      talon.getSimState().setMotorType(TalonFXSimState.MotorType.KrakenX44);
    }
    return talon;
  }
}
