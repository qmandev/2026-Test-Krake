package frc.simcheck;

import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DIOSim;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.commands.shooter.PrimeAndShootFixed;
import frc.robot.subsystems.IntakeRoller;
import frc.robot.subsystems.Shooter;

/**
 * Fix 7 sim check: with a (simulated) feeder beam break attached, PrimeAndShootFixed ends soon
 * after the last ball instead of running its full shootTime. Without a sensor it runs the full
 * time (behavior unchanged). Does not boot Robot: drives a Shooter + IntakeRoller + scheduler
 * directly, so the fake sensor can be wired in.
 */
@Tag("sim")
public class SimBeamBreakTest {
  static final int DIO = 5;
  static final List<String> failures = new ArrayList<>();

  static void out(String fmt, Object... a) { System.err.println("RESULT " + String.format(Locale.US, fmt, a)); }
  static void check(String id, boolean ok) { out("%s %s", id, ok ? "PASS" : "FAIL"); if (!ok) failures.add(id); }

  /** Runs the scheduler in real time until the command ends or maxS passes; returns run time. */
  static double run(Command cmd, double maxS, Runnable perLoop) throws InterruptedException {
    CommandScheduler.getInstance().schedule(cmd);
    double t0 = Timer.getFPGATimestamp();
    while (Timer.getFPGATimestamp() - t0 < maxS) {
      perLoop.run();
      CommandScheduler.getInstance().run();
      if (!CommandScheduler.getInstance().isScheduled(cmd)) break;
      Thread.sleep(20);
    }
    double t = Timer.getFPGATimestamp() - t0;
    CommandScheduler.getInstance().cancel(cmd);
    return t;
  }

  @Test
  void shootUntilEmpty() throws Exception {
    HAL.initialize(500, 0);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();

    Shooter shooter = new Shooter(DIO);
    IntakeRoller roller = new IntakeRoller();
    DIOSim beam = new DIOSim(DIO);
    beam.setValue(true);   // HIGH = beam clear (blocked reads LOW)

    // 3 balls queued. They move only while the feeder runs: each needs 0.3 s of feeder time and
    // blocks the beam for the first 0.1 s of it.
    final double[] feedStart = {-1};
    final double[] progress = {0};
    final double[] lastT = {Timer.getFPGATimestamp()};
    Runnable balls = () -> {
      double now = Timer.getFPGATimestamp();
      boolean feeding = SmartDashboard.getBoolean("Shooter/Feeder", false);
      if (feeding) {
        if (feedStart[0] < 0) feedStart[0] = now;
        progress[0] += now - lastT[0];
      }
      lastT[0] = now;
      int slot = (int) (progress[0] / 0.3);
      boolean blocked = slot < 3 && (progress[0] - slot * 0.3) < 0.1;
      beam.setValue(!blocked);
    };

    double withSensor = run(new PrimeAndShootFixed(shooter, roller, 55, 1, 10), 13, balls);
    double feedAt = feedStart[0] < 0 ? -1 : feedStart[0];
    out("F7 with beam break: PrimeAndShootFixed(primeTime 1, shootTime 10) ended after %.2f s, balls counted=%d",
        withSensor, shooter.getBallsShot());
    check("F7 shoot-until-empty ends early and counts balls",
        feedAt > 0 && withSensor < 4.0 && shooter.getBallsShot() == 3);

    Shooter noSensor = new Shooter(-1);
    double without = run(new PrimeAndShootFixed(noSensor, roller, 55, 1, 2), 6, () -> {});
    out("F7 without sensor: PrimeAndShootFixed(primeTime 1, shootTime 2) ran %.2f s (expect ~3.0)", without);
    check("F7 no sensor = fixed duration (unchanged)", without > 2.8 && without < 3.4);

    assertTrue(failures.isEmpty(), "Beam-break sim checks failed: " + failures);
  }
}
