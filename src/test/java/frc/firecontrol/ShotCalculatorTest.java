package frc.firecontrol;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

/**
 * PerformanceFix Fix 9, Phase 9c: pure-math tests of the shoot-on-the-move solver, written
 * before it is wired to the robot.
 *
 * <p>Uses a synthetic, smooth LUT (rpm = 1500 + 300·d, tof = 0.40 + 0.15·d). It checks the
 * solver's behavior, not the real shooter numbers; Phase 9a builds the real LUT from field data.
 */
class ShotCalculatorTest {
  static final Translation2d HUB = new Translation2d(4.6, 4.0);
  /** The solver treats a shot as valid when (hub − robot) · hubForward ≥ 0, i.e. the robot is on the −x side. */
  static final Translation2d HUB_FORWARD = new Translation2d(1, 0);

  static double lutRpm(double d) { return 1500 + 300 * d; }
  static double lutTof(double d) { return 0.40 + 0.15 * d; }

  static ShotCalculator calc() {
    ShotCalculator c = new ShotCalculator(new ShotCalculator.Config());
    for (double d = 0.5; d <= 5.0001; d += 0.25) c.loadLUTEntry(d, lutRpm(d), lutTof(d));
    return c;
  }

  /** Robot `dist` m in front of the hub (on the -x side), facing the hub (heading 0). */
  static Pose2d inFront(double dist) {
    return new Pose2d(HUB.getX() - dist, HUB.getY(), Rotation2d.kZero);
  }

  static ShotCalculator.ShotInputs inputs(Pose2d pose, double vxField, double vyField) {
    // heading 0 -> robot frame == field frame
    ChassisSpeeds v = new ChassisSpeeds(vxField, vyField, 0);
    return new ShotCalculator.ShotInputs(pose, v, v, HUB, HUB_FORWARD, 1.0);
  }

  @Test
  void stationaryMatchesRawLut() {
    ShotCalculator c = calc();
    double robotDist = 3.0;
    ShotCalculator.LaunchParameters r = c.calculate(inputs(inFront(robotDist), 0, 0));
    double launcherDist = robotDist - new ShotCalculator.Config().launcherOffsetX;
    assertTrue(r.isValid());
    assertEquals(0, r.iterationsUsed(), "stationary shot needs no solver iterations");
    assertEquals(lutRpm(launcherDist), r.rpm(), 1e-6);
    assertEquals(lutTof(launcherDist) + new ShotCalculator.Config().mechLatencyMs / 1000.0,
        r.timeOfFlightSec(), 1e-6);
    assertEquals(0.0, r.driveAngle().getDegrees(), 1e-6, "aims straight at the hub");
  }

  @Test
  void strafingLeftAimsRightOfHub() {
    ShotCalculator c = calc();
    ShotCalculator.LaunchParameters r = null;
    for (int i = 0; i < 5; i++) r = c.calculate(inputs(inFront(3.0), 0, 1.0));  // +y = left
    assertTrue(r.isValid());
    assertTrue(r.driveAngle().getDegrees() < -1.0,
        "moving left, the ball inherits +y velocity, so aim right (negative): " + r.driveAngle().getDegrees());

    ShotCalculator c2 = calc();
    ShotCalculator.LaunchParameters r2 = null;
    for (int i = 0; i < 5; i++) r2 = c2.calculate(inputs(inFront(3.0), 0, -1.0));
    assertEquals(-r.driveAngle().getDegrees(), r2.driveAngle().getDegrees(), 0.5, "mirror symmetric");
  }

  @Test
  void drivingTowardHubShortensTheShot() {
    ShotCalculator still = calc();
    ShotCalculator moving = calc();
    double rpmStill = still.calculate(inputs(inFront(3.0), 0, 0)).rpm();
    ShotCalculator.LaunchParameters r = null;
    for (int i = 0; i < 5; i++) r = moving.calculate(inputs(inFront(3.0), 1.0, 0));   // toward hub
    assertTrue(r.rpm() < rpmStill, "ball carries forward velocity, so less RPM: " + r.rpm() + " vs " + rpmStill);
  }

  @Test
  void convergesWithinFiveIterationsAcrossRange() {
    double[][] velocities = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1.5, 1.5}, {-2, 1}, {0.5, -2.5}};
    for (double dist = 1.0; dist <= 4.5; dist += 0.25) {
      for (double[] v : velocities) {
        ShotCalculator c = calc();   // cold start, no warm start
        ShotCalculator.LaunchParameters r = c.calculate(inputs(inFront(dist), v[0], v[1]));
        assertTrue(r.isValid(), "valid at d=" + dist);
        assertFalse(r.warmStartUsed());
        assertTrue(r.iterationsUsed() >= 1 && r.iterationsUsed() <= 5,
            String.format("d=%.2f v=(%.1f,%.1f): %d iterations", dist, v[0], v[1], r.iterationsUsed()));
      }
    }
  }

  @Test
  void rejectsOutOfEnvelopeShots() {
    ShotCalculator c = calc();
    assertFalse(c.calculate(inputs(inFront(6.0), 0, 0)).isValid(), "beyond maxScoringDistance");
    assertFalse(c.calculate(inputs(inFront(3.0), 0, 3.5)).isValid(), "above maxSOTMSpeed");
    Pose2d behind = new Pose2d(HUB.getX() + 2.0, HUB.getY(), Rotation2d.kPi);
    assertFalse(c.calculate(inputs(behind, 0, 0)).isValid(), "behind the hub");
  }
}
