package frc.robot.subsystems.turret;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

/** The turret's endpoint solver: travel is 225 deg clockwise to 135 deg counterclockwise. */
class TurretSolveTest {
  @Test
  void picksTheOneReachableAngle() {
    assertEquals(0.0, Turret.solve(0.0, 0.0), 1e-9);
    assertEquals(90.0, Turret.solve(90.0, 0.0), 1e-9);
    assertEquals(-90.0, Turret.solve(-90.0, 0.0), 1e-9);
    // 180 (straight back) is only reachable going clockwise.
    assertEquals(-180.0, Turret.solve(180.0, 0.0), 1e-9);
    // 170 counterclockwise is past the 135 end, so go the long way: -190.
    assertEquals(-190.0, Turret.solve(170.0, 0.0), 1e-9);
    assertEquals(-200.0, Turret.solve(160.0, -45.0), 1e-9);
    // Headings given past +/-180 wrap the same way.
    assertEquals(-90.0, Turret.solve(270.0, 0.0), 1e-9);
  }

  @Test
  void staysOnItsSideRightAtTheEndpoint() {
    // Endpoint direction is 135 = -225. Just past the 135 end, coming from that side: stay.
    assertEquals(136.0, Turret.solve(136.0, 134.0), 1e-9);
    // Same heading coming from the clockwise side: -224.
    assertEquals(-224.0, Turret.solve(136.0, -223.0), 1e-9);
    // Past the hysteresis it swings around.
    assertEquals(-220.0, Turret.solve(140.0, 134.0), 1e-9);
    assertEquals(130.0, Turret.solve(-230.0, -224.0), 1e-9);
  }

  @Test
  void neverLeavesTheTravel() {
    for (double heading = -720; heading <= 720; heading += 0.5) {
      for (double from : new double[] {-225, -45, 135}) {
        double angle = Turret.solve(heading, from);
        assertEquals(true, angle >= -227 && angle <= 137, "heading " + heading + " -> " + angle);
        assertEquals(0.0, Math.IEEEremainder(angle - heading, 360.0), 1e-6);
      }
    }
  }
}
