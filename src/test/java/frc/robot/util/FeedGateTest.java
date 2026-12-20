package frc.robot.util;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class FeedGateTest {
  @Test
  void waitsForSpeedAndMinPrime() {
    FeedGate g = FeedGate.forPrimeTime(1.0);  // min 0.5, initial fallback 2.0, recovery 0.5
    g.reset(10);
    assertFalse(g.shouldFeed(10.2, true));   // at speed but before min prime
    assertTrue(g.shouldFeed(10.6, true));
  }

  @Test
  void pausesDuringDipThenRecoveryFallback() {
    FeedGate g = FeedGate.forPrimeTime(1.0);
    g.reset(0);
    assertTrue(g.shouldFeed(1.0, true));
    assertFalse(g.shouldFeed(1.2, false));   // dip: pause
    assertFalse(g.shouldFeed(1.45, false));
    assertTrue(g.shouldFeed(1.6, false));    // out of tolerance > 0.5 s: feed anyway
    assertTrue(g.shouldFeed(5.0, true));
    assertFalse(g.shouldFeed(5.1, false));   // pause still works late in the window
  }

  @Test
  void initialFallbackWhenNeverAtSpeed() {
    FeedGate g = FeedGate.forPrimeTime(1.0);
    g.reset(0);
    assertFalse(g.shouldFeed(1.9, false));
    assertTrue(g.shouldFeed(2.1, false));
  }
}
