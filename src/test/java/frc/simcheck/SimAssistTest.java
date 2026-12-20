package frc.simcheck;

import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.LinkedHashSet;
import java.util.Set;

import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

import com.pathplanner.lib.auto.NamedCommands;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import edu.wpi.first.wpilibj.Preferences;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.GenericHIDSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.commands.vision.TagUtil;

/**
 * Sim checks for PerformanceFix Fixes 10 (hub-active tracker + rumble), 2 (at-speed feed gate),
 * 5 (vision in auto, multi-tag only) and 6 (AimAndShoot).
 *
 * <p>The flywheel uses Shooter's sim-only first-order plant (tau 0.3 s, 12 % dip per simulated
 * ball). That is enough to exercise the gating logic, but it is NOT a tuned physics model, so
 * timings are indicative only.
 *
 * <p>Opt-in: {@code ./gradlew test -PsimTests}.
 */
@Tag("sim")
public class SimAssistTest extends SimHarness {
  static final GenericHIDSim driver1 = new GenericHIDSim(0);

  static boolean flag(String key) { return SmartDashboard.getBoolean(key, false); }
  static double flywheelRef() { return rc.shooter.ShooterRight.getClosedLoopReference().getValueAsDouble(); }
  static void cancelShooter() throws InterruptedException { btn2(1, true); sleep(0.15); btn2(1, false); sleep(0.15); }

  /** Polls a dashboard flag; returns seconds until it first reads true, or -1. */
  static double timeUntil(String key, double maxS) throws InterruptedException {
    long t0 = System.nanoTime();
    while ((System.nanoTime() - t0) / 1e9 < maxS) {
      if (flag(key)) return (System.nanoTime() - t0) / 1e9;
      Thread.sleep(10);
    }
    return -1;
  }

  /** Counts true→false transitions of a dashboard flag over a window. */
  static int fallingEdges(String key, double s) throws InterruptedException {
    int n = 0; boolean last = flag(key);
    long t0 = System.nanoTime();
    while ((System.nanoTime() - t0) / 1e9 < s) {
      boolean v = flag(key);
      if (last && !v) n++;
      last = v;
      Thread.sleep(10);
    }
    return n;
  }

  @Test
  void assistFixes() throws Exception {
    boot();
    neutralSticks();

    // ---------------- Fix 10: hub-active tracker + rumble ----------------
    DriverStationSim.setGameSpecificMessage("B");   // Blue won AUTO -> Blue inactive in Shift 1
    DriverStationSim.setMatchTime(135);             // Transition shift
    ds(true, false, AllianceStationID.Blue1); sleep(0.5);
    boolean transitionActive = flag("Teleop/Our Hub Active");
    DriverStationSim.setMatchTime(120); DriverStationSim.notifyNewData(); sleep(0.1);
    boolean shift1Active = flag("Teleop/Our Hub Active");
    double rumbleOnFlip = driver1.getRumble(RumbleType.kLeftRumble);
    sleep(0.5);
    double rumbleAfter = driver1.getRumble(RumbleType.kLeftRumble);
    DriverStationSim.setMatchTime(90); DriverStationSim.notifyNewData(); sleep(0.1);
    boolean shift2Active = flag("Teleop/Our Hub Active");
    double rumbleFlip2 = driver1.getRumble(RumbleType.kLeftRumble);
    DriverStationSim.setMatchTime(20); DriverStationSim.notifyNewData(); sleep(0.5);
    boolean endgameActive = flag("Teleop/Our Hub Active");
    ds(false, false, AllianceStationID.Red1); sleep(0.3);
    ds(true, false, AllianceStationID.Red1);
    DriverStationSim.setMatchTime(120); DriverStationSim.notifyNewData(); sleep(0.5);
    boolean redShift1Active = flag("Teleop/Our Hub Active");
    DriverStationSim.setGameSpecificMessage(""); DriverStationSim.setMatchTime(-1); DriverStationSim.notifyNewData(); sleep(0.5);
    boolean unknownActive = flag("Teleop/Our Hub Active");
    out("F10 blue: transition=%b shift1=%b shift2=%b endgame=%b | red shift1=%b | no data=%b",
        transitionActive, shift1Active, shift2Active, endgameActive, redShift1Active, unknownActive);
    out("F10 rumble: on flip=%.1f, 0.5 s later=%.1f, next flip=%.1f", rumbleOnFlip, rumbleAfter, rumbleFlip2);
    check("F10 hub-active per shift", transitionActive && !shift1Active && shift2Active && endgameActive
        && redShift1Active && unknownActive);
    check("F10 rumble pulses on flip", rumbleOnFlip > 0.5 && rumbleAfter == 0 && rumbleFlip2 > 0.5);
    ds(false, false, AllianceStationID.Blue1); sleep(0.3);
    ds(true, false, AllianceStationID.Blue1); sleep(0.5);

    // ---------------- Fix 2: at-speed feed gate ----------------
    // a) teleop: driver-2 X (50 RPS), driver-1 LT held from the same instant
    axis(2, 1.0);
    btn2(3, true); sleep(0.1); btn2(3, false);
    double atSpeedT = timeUntil("Shooter/At Speed", 3.0);
    boolean feedingWhenAtSpeed = flag("Shooter/Feeder");
    int pauses = fallingEdges("Shooter/Feeder", 3.0);
    axis(2, 0); sleep(0.2);
    cancelShooter();
    out("F2a X then LT held: at speed after %.2f s, feeder pauses during 3 s of shooting=%d (sim ball every 0.5 s)",
        atSpeedT, pauses);
    check("F2a LT feeds only at speed, pauses on dips", atSpeedT > 0.3 && pauses >= 2);

    // b) auto: PrimeAndShootFixed from standstill vs after AutoPrime pre-spin (Fix 3 + Fix 2)
    Command cold = onRobot(() -> { Command c = NamedCommands.getCommand("RightPrimeAndShoot"); CommandScheduler.getInstance().schedule(c); return c; });
    double coldFeed = timeUntil("Shooter/Feeder", 3.0);
    onRobotRun(() -> CommandScheduler.getInstance().cancel(cold));
    cancelShooter(); sleep(1.5);
    Command prime = onRobot(() -> { Command c = NamedCommands.getCommand("AutoPrime"); CommandScheduler.getInstance().schedule(c); return c; });
    sleep(1.5);
    onRobotRun(() -> CommandScheduler.getInstance().cancel(prime));
    Command warm = onRobot(() -> { Command c = NamedCommands.getCommand("RightPrimeAndShoot"); CommandScheduler.getInstance().schedule(c); return c; });
    double warmFeed = timeUntil("Shooter/Feeder", 3.0);
    onRobotRun(() -> CommandScheduler.getInstance().cancel(warm));
    cancelShooter();
    out("F2b RightPrimeAndShoot first feed: cold %.2f s, after AutoPrime pre-spin %.2f s (was a fixed 1.00 s)", coldFeed, warmFeed);
    check("F2b feed waits for speed; pre-spun wheel feeds early", coldFeed > 0.5 && warmFeed > 0 && warmFeed < 0.7);

    // c) tunable at-speed tolerance (prep for the robot test): a huge floor -> "at speed" at once
    Preferences.setDouble("Shots/AtSpeedTolFloorRPS", 100);
    btn2(3, true); sleep(0.1); btn2(3, false);
    double atSpeedWide = timeUntil("Shooter/At Speed", 1.0);
    cancelShooter();
    Preferences.setDouble("Shots/AtSpeedTolFloorRPS", 2.0);
    out("F2c Shots/AtSpeedTolFloorRPS=100 -> at speed after %.2f s (default floor 2: ~0.8 s)", atSpeedWide);
    check("F2c at-speed tolerance tunable from dashboard", atSpeedWide >= 0 && atSpeedWide < 0.3);

    // d) shot log (Fix 5 test prep): the last RightPrimeAndShoot start was recorded with a distance
    String lastShot = SmartDashboard.getString("ShotLog/Last", "");
    double lastDist = SmartDashboard.getNumber("ShotLog/Last Distance (m)", -1);
    out("F5-prep ShotLog/Last = %s", lastShot);
    check("F5-prep shot log records shot starts", lastShot.contains("PrimeAndShootFixed 55 rps") && lastDist > 0);

    // ---------------- Fix 5: vision in auto, multi-tag only ----------------
    ds(false, false, AllianceStationID.Blue1); sleep(0.3);
    String[] cams = {"FRONT", "RIGHT", "LEFT"};
    for (String c : cams) SmartDashboard.putString("Vision/" + c + "/Filter Reject Reason", "SENTINEL");
    ds(true, true, AllianceStationID.Blue1);
    sleep(0.5);
    setPose(new Pose2d(3.0, 5.5, Rotation2d.fromDegrees(-30)));   // FRONT sees several tags here
    sleep(0.5);
    boolean multiTagInAuto = flag("Vision/MultiTagOnly");
    Set<String> reasons = new LinkedHashSet<>();
    for (int i = 0; i < 100; i++) {
      for (String c : cams) reasons.add(SmartDashboard.getString("Vision/" + c + "/Filter Reject Reason", "?"));
      sleep(0.02);
    }
    boolean visionRanInAuto = reasons.stream().anyMatch(r -> !r.equals("SENTINEL"));
    boolean acceptedInAuto = reasons.contains("Passed");
    ds(false, false, AllianceStationID.Blue1); sleep(0.3);
    ds(true, false, AllianceStationID.Blue1); sleep(0.5);
    boolean multiTagInTeleop = flag("Vision/MultiTagOnly");
    // Vision speed gate (Fix 5 tuning knob): with a tiny limit, driving rejects vision frames.
    Preferences.setDouble("Vision/MaxSpeedForUpdateMps", 0.05);
    setPose(new Pose2d(3.0, 5.5, Rotation2d.fromDegrees(-30)));
    axis(1, -0.3);  // drive forward (translation speed > the 0.05 m/s limit)
    axis(4, 0.4);   // while turning, so several tags pass through the cameras' view
    Set<String> movingReasons = new LinkedHashSet<>();
    for (int i = 0; i < 60; i++) {
      for (String c : cams) movingReasons.add(SmartDashboard.getString("Vision/" + c + "/Filter Reject Reason", "?"));
      sleep(0.02);
    }
    axis(4, 0); axis(1, 0);
    Preferences.setDouble("Vision/MaxSpeedForUpdateMps", 0.0);
    boolean speedGateWorks = movingReasons.stream().anyMatch(r -> r.startsWith("Moving too fast"));
    out("F5-prep Vision/MaxSpeedForUpdateMps=0.05 while driving -> reasons %s", movingReasons);
    check("F5-prep vision speed gate tunable", speedGateWorks);
    out("F5 MultiTagOnly auto=%b teleop=%b | filter reasons seen in auto: %s", multiTagInAuto, multiTagInTeleop, reasons);
    check("F5 vision runs in auto, multi-tag only", multiTagInAuto && !multiTagInTeleop && visionRanInAuto);
    check("F5 multi-tag frames accepted in auto", acceptedInAuto);

    // ---------------- Fix 6: AimAndShoot (driver-1 A) ----------------
    for (AllianceStationID st : new AllianceStationID[] {AllianceStationID.Blue1, AllianceStationID.Red1}) {
      String side = st == AllianceStationID.Blue1 ? "BLUE" : "RED";
      ds(false, false, st); sleep(0.3);
      ds(true, false, st); sleep(0.5);
      Translation2d hub = TagUtil.getHubCenterTranslation();
      double dx = st == AllianceStationID.Blue1 ? -2.5 : 2.5;
      // 2.5 m from the hub, facing 90° away from it
      Pose2d start = new Pose2d(hub.plus(new Translation2d(dx, 0.3)), Rotation2d.fromDegrees(90));
      setPose(start);
      btn(1, true);
      double aimedT = timeUntil("AimAndShoot/Aimed", 3.0);
      double readyT = timeUntil("AimAndShoot/Ready", 3.0);
      sleep(0.5);
      double err = SmartDashboard.getNumber("AimAndShoot/Heading Error (deg)", 999);
      String owner = onRobot(() -> { Command c = CommandScheduler.getInstance().requiring(dt); return c == null ? "none" : c.getName(); });
      // driver-2 A (universal cancel) must interrupt it
      btn2(1, true); sleep(0.2); btn2(1, false); sleep(0.2);
      boolean stillRunning = onRobot(() -> { Command c = CommandScheduler.getInstance().requiring(rc.shooter); return c != null && c.getName().equals("AimAndShoot"); });
      btn(1, false); sleep(0.3);
      boolean flywheelOff = !flag("Shooter/Flywheel");
      out("F6 %s: owner=%s aimed after %.2f s, ready (aimed + at speed, feeding) after %.2f s, heading err %.2f deg, after driver-2 A running=%b, flywheel off after release=%b",
          side, owner, aimedT, readyT, err, stillRunning, flywheelOff);
      check("F6 " + side + " AimAndShoot aims, spins, feeds", owner.equals("AimAndShoot") && aimedT > 0 && readyT > 0 && err < 2.0);
      check("F6 " + side + " driver-2 A cancels; release stops shooter", !stillRunning && flywheelOff);
    }

    // Fix 6 tunable aim tolerance: with AimStartTolDeg = 0 it can never be "aimed", so it never feeds
    Preferences.setDouble("Shots/AimStartTolDeg", 0.0);
    ds(false, false, AllianceStationID.Blue1); sleep(0.3);
    ds(true, false, AllianceStationID.Blue1); sleep(0.5);
    btn(1, true);
    double readyZeroTol = timeUntil("AimAndShoot/Ready", 2.5);
    btn(1, false); sleep(0.3);
    Preferences.setDouble("Shots/AimStartTolDeg", 2.0);
    out("F6c Shots/AimStartTolDeg=0 -> ready after %.2f s (-1 = never, expected)", readyZeroTol);
    check("F6c aim tolerance tunable from dashboard", readyZeroTol < 0);

    shutdown();
    assertTrue(failures.isEmpty(), "Assist sim checks failed: " + failures);
  }
}
