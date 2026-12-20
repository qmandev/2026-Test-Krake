package frc.simcheck;

import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

import com.pathplanner.lib.commands.PathPlannerAuto;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

/**
 * Runs every PathPlanner auto in the real robot code (blue, autonomous enabled, sim) and records
 * the command timeline through the scheduler's global hooks: which commands start, finish, or are
 * interrupted (and by what), plus when the flywheel and feeder are first commanded.
 *
 * <p>Check, per auto: it is never interrupted by another command (e.g. an EventTrigger command
 * that requires a subsystem the auto holds — the scheduler then cancels the whole auto). Autos
 * that run past the 15 s autonomous period are reported as WARN, not failed (a strategy choice).
 * Timeline lines are printed for comparison across commits.
 *
 * <p>Opt-in: {@code ./gradlew test -PsimTests} (~3 min for all autos).
 */
@Tag("sim")
public class SimAutosTest extends SimHarness {
  static final String[] AUTOS = {
    "CenterShoot", "LeftDoubleSwipe", "LeftNeutral", "LeftShoot", "LeftShootDepot",
    "LeftSingleSwipe", "RightDoubleSwipe", "RightNeutral", "RightShoot", "RightShootHuman",
    "RightSingleSwipe",
  };

  /**
   * Autos with a known, documented failure (PerformanceFix.md "Bug-fix status log"): reported as
   * KNOWN ISSUE instead of failing, so the suite still catches new regressions. Remove an entry
   * once it is fixed — the test prints a reminder when a known issue starts passing.
   *
   * <p>LeftNeutral / RightNeutral: cancelled ~0.07 s in by the TrigArmDown EventTrigger's
   * ArmToSetpoint, which requires the arm subsystem the running auto also holds (pre-existing).
   */
  static final java.util.Set<String> KNOWN_CANCELLED = java.util.Set.of("LeftNeutral", "RightNeutral");

  static final List<String> events = new ArrayList<>();
  static volatile long t0 = System.nanoTime();
  static volatile Command autoCmd;
  static volatile String autoEnd = "running";

  static double now() { return (System.nanoTime() - t0) / 1e9; }

  static void ev(String s) {
    synchronized (events) { events.add(String.format(Locale.US, "t=%5.2f %s", now(), s)); }
  }

  static boolean ignored(Command c) {
    String n = c.getName();
    return n.equals("SimTestPump") || n.equals("RunCommand"); // pump, default drive
  }

  @Test
  void runAllAutos() throws Exception {
    CommandScheduler cs = CommandScheduler.getInstance();
    cs.onCommandInitialize(c -> { if (!ignored(c)) ev("INIT " + c.getName()); });
    cs.onCommandFinish(c -> {
      if (c == autoCmd) autoEnd = String.format(Locale.US, "FINISHED at %.2f s", now());
      else if (!ignored(c)) ev("FINISH " + c.getName());
    });
    cs.onCommandInterrupt((c, by) -> {
      String who = by.map(Command::getName).orElse("(cancel/disable)");
      if (c == autoCmd) autoEnd = String.format(Locale.US, "INTERRUPTED at %.2f s by %s", now(), who);
      else if (!ignored(c)) ev("INTERRUPT " + c.getName() + " by " + who);
    });
    boot();

    for (String name : AUTOS) {
      neutralSticks();
      ds(false, true, AllianceStationID.Blue1); sleep(0.6);
      ds(true, true, AllianceStationID.Blue1); sleep(0.3);
      synchronized (events) { events.clear(); }
      autoEnd = "running";
      double flywheelOn = -1, feederOn = -1;

      t0 = System.nanoTime();
      autoCmd = onRobot(() -> { Command c = new PathPlannerAuto(name); CommandScheduler.getInstance().schedule(c); return c; });
      while (now() < 25) {
        // Shooter sets these on setUpperPower/setLowerPower and clears them on stop (and in
        // disabledInit), so they reflect what is currently commanded.
        if (flywheelOn < 0 && SmartDashboard.getBoolean("Shooter/Flywheel", false)) flywheelOn = now();
        if (feederOn < 0 && SmartDashboard.getBoolean("Shooter/Feeder", false)) feederOn = now();
        if (!autoEnd.equals("running")) break;
        sleep(0.02);
      }
      sleep(0.3); // let event-trigger commands report
      ds(false, true, AllianceStationID.Blue1); sleep(0.3);

      out("AUTO %-16s %s | flywheelFirstCommanded=%s feederFirstCommanded=%s", name, autoEnd,
          flywheelOn < 0 ? "never" : String.format(Locale.US, "%.2f s", flywheelOn),
          feederOn < 0 ? "never" : String.format(Locale.US, "%.2f s", feederOn));
      synchronized (events) { for (String e : events) out("  %s %s", name, e); }
      boolean cancelledByCommand = autoEnd.startsWith("INTERRUPTED") && !autoEnd.endsWith("(cancel/disable)");
      boolean timedOut = autoEnd.equals("running") || autoEnd.endsWith("(cancel/disable)");
      double endT = autoEnd.startsWith("FINISHED") ? Double.parseDouble(autoEnd.replaceAll("[^0-9.]", "")) : 99;
      if (!cancelledByCommand && (timedOut || endT > 15.0)) out("AUTO %-16s WARN longer than the 15 s autonomous period", name);
      if (KNOWN_CANCELLED.contains(name)) {
        out("AUTO %-16s %s", name, cancelledByCommand
            ? "KNOWN ISSUE: cancelled by an EventTrigger command (see PerformanceFix.md)"
            : "NOTE: known issue no longer reproduces - remove it from KNOWN_CANCELLED");
      } else {
        check("AUTO " + name + " not cancelled by another command", !cancelledByCommand);
      }
    }

    shutdown();
    assertTrue(failures.isEmpty(), "Auto sim checks failed: " + failures);
  }
}
