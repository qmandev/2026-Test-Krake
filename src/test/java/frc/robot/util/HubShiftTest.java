package frc.robot.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Optional;

import org.junit.jupiter.api.Test;

import edu.wpi.first.wpilibj.DriverStation.Alliance;

class HubShiftTest {
  static final Optional<Alliance> BLUE = Optional.of(Alliance.Blue), RED = Optional.of(Alliance.Red);

  @Test
  void blueWonAuto() {
    // Blue won AUTO -> Blue inactive in Shifts 1 and 3, Red inactive in Shifts 2 and 4.
    double[] times = {135, 129, 106, 104, 81, 79, 56, 54, 31, 30, 10};
    boolean[] blue = {true, false, false, true, true, false, false, true, true, true, true};
    for (int i = 0; i < times.length; i++) {
      assertEquals(blue[i], HubShift.isOurHubActive("B", BLUE, times[i]), "blue @" + times[i]);
      boolean inShift = times[i] <= 130 && times[i] > 30;
      assertEquals(inShift ? !blue[i] : true, HubShift.isOurHubActive("B", RED, times[i]), "red @" + times[i]);
    }
  }

  @Test
  void redWonAuto() {
    assertTrue(HubShift.isOurHubActive("R", BLUE, 120));      // Shift 1: red sits out
    assertEquals(false, HubShift.isOurHubActive("R", RED, 120));
    assertEquals(false, HubShift.isOurHubActive("R", BLUE, 90)); // Shift 2: blue sits out
  }

  @Test
  void unknownDefaultsActive() {
    assertTrue(HubShift.isOurHubActive("", BLUE, 120));
    assertTrue(HubShift.isOurHubActive("B", Optional.empty(), 120));
    assertTrue(HubShift.isOurHubActive("B", BLUE, -1));
    assertTrue(HubShift.isOurHubActive("X", BLUE, 120));
  }
}
