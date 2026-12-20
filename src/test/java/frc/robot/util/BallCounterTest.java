package frc.robot.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class BallCounterTest {
  @Test
  void countsBallsLeavingBeamOnlyWhileFeeding() {
    BallCounter c = new BallCounter(0);
    c.update(0.0, true, false);
    c.update(0.1, false, false);   // left the beam, feeder never ran: not a shot (e.g. intake jostle)
    assertEquals(0, c.getBallsShot());
    c.update(0.2, true, true);
    c.update(0.3, false, true);    // shot 1
    c.update(0.5, true, true);
    c.update(0.6, false, true);    // shot 2
    assertEquals(2, c.getBallsShot());
    assertEquals(0.4, c.getTimeSinceLastBall(1.0), 1e-9);
    c.update(1.0, true, true);
    c.update(1.1, true, false);    // at-speed gate pauses the feeder
    c.update(1.2, false, false);   // ball coasts out 0.2 s after the feeder last ran: counts
    assertEquals(3, c.getBallsShot());
    c.update(2.0, true, false);
    c.update(2.1, false, false);   // feeder off for 0.9 s+: not a shot
    assertEquals(3, c.getBallsShot());
  }

  @Test
  void earlyExitNeedsSensorFeedingTimeAndQuiet() {
    assertFalse(BallCounter.shouldEndEarly(false, 5, 5, 0.5));  // no sensor: never
    assertFalse(BallCounter.shouldEndEarly(true, 0.3, 5, 0.5)); // feeding only 0.3 s
    assertFalse(BallCounter.shouldEndEarly(true, 2, 0.2, 0.5)); // ball seen 0.2 s ago
    assertTrue(BallCounter.shouldEndEarly(true, 2, 0.6, 0.5));
  }
}
