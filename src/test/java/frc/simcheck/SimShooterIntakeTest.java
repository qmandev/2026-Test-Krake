package frc.simcheck;

import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

import com.pathplanner.lib.auto.NamedCommands;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.wpilibj.Preferences;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

/**
 * Sim checks for PerformanceFix Fixes 3 (AutoPrime spins the flywheel), 4 (arm/roller split +
 * requirements) and 8 (dashboard-tunable shot speeds).
 *
 * <p>Written only against APIs that exist before and after those fixes (Shooter, NamedCommands,
 * Preferences, scheduler hooks), so the same file runs on an older commit for an A/B baseline.
 *
 * <p>Opt-in: {@code ./gradlew test -PsimTests} (~30 s).
 */
@Tag("sim")
public class SimShooterIntakeTest extends SimHarness {
  static final List<String> interrupts = new ArrayList<>();

  static double flywheelRef() { return rc.shooter.ShooterRight.getClosedLoopReference().getValueAsDouble(); }
  static double feederRef() { return rc.shooter.IndexerRight.getClosedLoopReference().getValueAsDouble(); }
  static boolean near(double a, double b) { return Math.abs(a - b) < 0.5; }
  static void pov2(int deg) { DriverStationSim.setJoystickPOV(1, 0, deg); DriverStationSim.notifyNewData(); }
  /** Driver 2 A = universal shooter cancel. */
  static void cancelShooter() throws InterruptedException { btn2(1, true); sleep(0.15); btn2(1, false); sleep(0.15); }

  @Test
  void shooterIntakeFixes() throws Exception {
    CommandScheduler.getInstance().onCommandInterrupt((c, by) -> {
      synchronized (interrupts) { interrupts.add(c.getName() + " by " + by.map(Command::getName).orElse("(cancel)")); }
    });
    boot();
    neutralSticks();
    ds(false, false, AllianceStationID.Blue1); sleep(0.5);
    ds(true, false, AllianceStationID.Blue1); sleep(0.5);

    // ---------------- Fix 3: AutoPrime commands the flywheel ----------------
    boolean flyFlagBefore = SmartDashboard.getBoolean("Shooter/Flywheel", false);
    Command autoPrime = onRobot(() -> { Command c = NamedCommands.getCommand("AutoPrime"); CommandScheduler.getInstance().schedule(c); return c; });
    sleep(0.4);
    boolean flyFlag = SmartDashboard.getBoolean("Shooter/Flywheel", false);
    double fly3 = flywheelRef();
    onRobotRun(() -> CommandScheduler.getInstance().cancel(autoPrime));
    cancelShooter();
    out("F3 AutoPrime: flywheelCommanded=%b (before %b) flywheelRef=%.1f rps (expect 55)", flyFlag, flyFlagBefore, fly3);
    check("F3 AutoPrime spins flywheel", flyFlag && near(fly3, 55));

    // ---------------- Fix 4a: driver-2 A cancels a running PrimeAndShoot ----------------
    Command pas = onRobot(() -> { Command c = NamedCommands.getCommand("PrimeAndShoot"); CommandScheduler.getInstance().schedule(c); return c; });
    sleep(0.5);
    boolean runningBefore = onRobot(() -> CommandScheduler.getInstance().isScheduled(pas));
    cancelShooter();
    boolean runningAfter = onRobot(() -> CommandScheduler.getInstance().isScheduled(pas));
    onRobotRun(() -> CommandScheduler.getInstance().cancel(pas));
    sleep(0.2);
    out("F4a PrimeAndShoot running=%b, after driver-2 A running=%b (expect false)", runningBefore, runningAfter);
    check("F4a driver-2 A cancels PrimeAndShoot", runningBefore && !runningAfter);

    // ---------------- Fix 4b: ArmToSetpoint (POV up) interrupts ArmUpAndDown (LB) ----------------
    synchronized (interrupts) { interrupts.clear(); }
    btn2(5, true); sleep(0.5);           // driver 2 LB: ArmUpAndDown (whileTrue)
    pov2(0); sleep(0.4); pov2(-1);       // driver 2 POV up: ArmToSetpoint
    sleep(0.3);
    btn2(5, false); sleep(0.3);
    boolean armUpDownInterruptedByArmToSetpoint;
    synchronized (interrupts) {
      armUpDownInterruptedByArmToSetpoint = interrupts.stream().anyMatch(s -> s.startsWith("ArmUpAndDown by ArmToSetpoint"));
      out("F4b interrupts: %s", interrupts);
    }
    check("F4b ArmToSetpoint interrupts ArmUpAndDown", armUpDownInterruptedByArmToSetpoint);

    // ---------------- Fix 8: dashboard-tunable shot speeds ----------------
    // a) driver-2 X (teleop score) reads Shots/TeleopScoreRPS at press time
    Preferences.setDouble("Shots/TeleopScoreRPS", 47);
    sleep(0.2);
    btn2(3, true); sleep(0.2); btn2(3, false); sleep(0.2);
    double flyX = flywheelRef();
    cancelShooter();
    out("F8a TeleopScoreRPS=47 -> driver-2 X flywheelRef=%.1f rps (default 50)", flyX);
    check("F8a teleop score speed tunable", near(flyX, 47));

    // b) PrimeAndShootFixed reads Shots/AutonomousRPS at start; fixed feeder stays 90 by default
    Preferences.setDouble("Shots/AutonomousRPS", 52);
    sleep(0.2);
    Command fixed = onRobot(() -> { Command c = NamedCommands.getCommand("RightPrimeAndShoot"); CommandScheduler.getInstance().schedule(c); return c; });
    sleep(0.4);
    double flyFixed = flywheelRef();
    // Since Fix 2 the feeder pauses during between-ball dips, so take the max over a window
    // instead of one instant.
    double feedFixed = 0;
    for (int i = 0; i < 75; i++) { feedFixed = Math.max(feedFixed, feederRef()); sleep(0.02); }
    onRobotRun(() -> CommandScheduler.getInstance().cancel(fixed));
    cancelShooter();
    out("F8b AutonomousRPS=52 -> RightPrimeAndShoot flywheelRef=%.1f rps (default 55), feederRef=%.1f rps (expect 90)", flyFixed, feedFixed);
    check("F8b autonomous speed tunable, fixed feeder unchanged", near(flyFixed, 52) && near(feedFixed, 90));

    // restore defaults so the persisted sim preferences don't leak into later runs
    Preferences.setDouble("Shots/TeleopScoreRPS", 50);
    Preferences.setDouble("Shots/AutonomousRPS", 55);
    sleep(0.2);

    shutdown();
    assertTrue(failures.isEmpty(), "Shooter/intake sim checks failed: " + failures);
  }
}
