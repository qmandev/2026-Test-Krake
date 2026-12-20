package frc.simcheck;

import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.ConcurrentLinkedQueue;
import java.util.concurrent.TimeUnit;
import java.util.function.Supplier;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Robot;
import frc.robot.RobotContainer;
import frc.robot.subsystems.CommandSwerveDrivetrain;

/**
 * Shared harness for the opt-in, real-time robot simulation tests ({@code @Tag("sim")}).
 *
 * <p>Boots the real {@link Robot} on a background thread, exposes DS / Xbox-controller input via
 * {@link DriverStationSim}, and runs test actions on the robot thread through a pump command so
 * scheduler state is never touched concurrently. One robot per JVM: build.gradle forks a JVM per
 * test class when {@code -PsimTests} is set.
 */
public abstract class SimHarness {
  static final List<String> failures = new ArrayList<>();
  static final ConcurrentLinkedQueue<Runnable> Q = new ConcurrentLinkedQueue<>();
  static Robot robot;
  static RobotContainer rc;
  static CommandSwerveDrivetrain dt;

  /** Boots the robot code and starts its main loop; returns once it has been running ~3 s. */
  static void boot() throws Exception {
    HAL.initialize(500, 0);
    for (int s = 0; s < 2; s++) {
      DriverStationSim.setJoystickAxisCount(s, 6);
      DriverStationSim.setJoystickButtonCount(s, 10);
      DriverStationSim.setJoystickPOVCount(s, 1);
      DriverStationSim.setJoystickPOV(s, 0, -1);
      DriverStationSim.setJoystickIsXbox(s, true);
    }
    ds(false, false, AllianceStationID.Blue1);

    robot = new Robot();
    Field f = Robot.class.getDeclaredField("m_robotContainer");
    f.setAccessible(true);
    rc = (RobotContainer) f.get(robot);
    dt = rc.drivetrain;

    CommandScheduler.getInstance().schedule(Commands.run(() -> {
      Runnable r; while ((r = Q.poll()) != null) r.run();
    }).ignoringDisable(true).withName("SimTestPump"));

    Thread rt = new Thread(robot::startCompetition, "robot");
    rt.setDaemon(true);
    rt.start();
    sleep(3.0);
  }

  static void shutdown() throws InterruptedException {
    ds(false, false, AllianceStationID.Blue1);
    sleep(0.3);
    robot.endCompetition();
  }

  static void check(String id, boolean ok) {
    out("%s %s", id, ok ? "PASS" : "FAIL");
    if (!ok) failures.add(id);
  }

  /** Runs {@code s} on the robot thread (next loop) and returns its result. */
  static <T> T onRobot(Supplier<T> s) throws Exception {
    CompletableFuture<T> f = new CompletableFuture<>();
    Q.add(() -> { try { f.complete(s.get()); } catch (Throwable t) { f.completeExceptionally(t); } });
    return f.get(5, TimeUnit.SECONDS);
  }
  static void onRobotRun(Runnable r) throws Exception { onRobot(() -> { r.run(); return null; }); }
  static void sleep(double s) throws InterruptedException { Thread.sleep((long) (s * 1000)); }
  static void out(String fmt, Object... a) { System.err.println("RESULT " + String.format(Locale.US, fmt, a)); }

  static void ds(boolean enabled, boolean auto, AllianceStationID st) {
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAllianceStationId(st);
    DriverStationSim.setAutonomous(auto);
    DriverStationSim.setTest(false);
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
  }
  /** Driver 1 (port 0) axis: 0 LX, 1 LY, 2 LT, 3 RT, 4 RX, 5 RY. */
  static void axis(int a, double v) { DriverStationSim.setJoystickAxis(0, a, v); DriverStationSim.notifyNewData(); }
  /** Driver 1 (port 0) button: 1 A, 2 B, 3 X, 4 Y, 5 LB, 6 RB. */
  static void btn(int b, boolean s) { DriverStationSim.setJoystickButton(0, b, s); DriverStationSim.notifyNewData(); }
  /** Driver 2 (port 1) button. */
  static void btn2(int b, boolean s) { DriverStationSim.setJoystickButton(1, b, s); DriverStationSim.notifyNewData(); }
  static Pose2d pose() { return dt.getState().Pose; }
  /** True if any listed camera reported a pose estimate at any point during the window. */
  static boolean anyEstimateDuring(double seconds, String... cams) throws InterruptedException {
    long end = System.nanoTime() + (long) (seconds * 1e9);
    while (System.nanoTime() < end) {
      for (String c : cams)
        if (SmartDashboard.getBoolean("Vision/" + c + "/Pose Estimation Available", false)) return true;
      Thread.sleep(5);
    }
    return false;
  }
  static void setPose(Pose2d p) throws Exception { onRobotRun(() -> dt.resetPose(p)); sleep(0.3); onRobotRun(() -> dt.resetPose(p)); sleep(0.2); }
  static void neutralSticks() {
    for (int a = 0; a < 6; a++) axis(a, 0);
    for (int b = 1; b <= 10; b++) { btn(b, false); btn2(b, false); }
  }
}
