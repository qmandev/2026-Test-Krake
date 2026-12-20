package frc.simcheck;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.PathPlannerLogging;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.Vision;

/**
 * Headless, real-time simulation check for PerformanceFix Fixes 11-15.
 *
 * <p>Boots the real Robot (Phoenix 6 swerve sim + PhotonVision VisionSystemSim), drives the
 * DS and driver-1 Xbox controller through DriverStationSim, and prints {@code RESULT} lines.
 * Fails if any Fix 11/12/13/15 check fails; Fix 14 (path tracking) is reported for
 * information only.
 *
 * <p><b>Opt-in</b> (tagged {@code sim}; excluded from {@code ./gradlew build}/{@code test}):
 * <pre>./gradlew test -PsimTests</pre>
 * Takes ~75 s of real time (plus SimAutosTest). Close any running {@code simulateJava} / sim GUI first — they share
 * the NetworkTables ports. Results and the A/B baseline are recorded in PerformanceFix.md
 * ("Bug-fix status log"). To get a baseline, run the same file on an older commit in a
 * {@code git worktree}.
 */
@Tag("sim")
public class SimFixesTest extends SimHarness {
  static final List<double[]> track = new ArrayList<>(); // [errMeters]

  @Test
  void simFixes() throws Exception {
    PathPlannerLogging.setLogTargetPoseCallback(t -> {
      synchronized (track) { track.add(new double[] { t.getTranslation().getDistance(dt.getState().Pose.getTranslation()) }); }
    });
    boot();

    // ---------------- Fix 11: stale vision poses ----------------
    neutralSticks();
    ds(false, false, AllianceStationID.Blue1); sleep(0.5);
    ds(true, false, AllianceStationID.Blue1); sleep(0.5);
    Pose2d seen = new Pose2d(2.5, 4.0, Rotation2d.kZero);
    setPose(seen);
    sleep(1.0);
    // The per-camera flag is true only on loops that received a new frame, so sample a window
    // rather than a single instant.
    boolean frontBefore = anyEstimateDuring(1.0, "FRONT");
    onRobotRun(() -> Vision.visionSim.clearCameras());
    sleep(0.5);
    boolean anyAfter = anyEstimateDuring(1.0, "FRONT", "RIGHT", "LEFT");
    Pose2d elsewhere = new Pose2d(2.5, 2.0, Rotation2d.kZero);
    setPose(elsewhere);
    sleep(2.0);
    Pose2d p11 = pose();
    double drift = p11.getTranslation().getDistance(elsewhere.getTranslation());
    out("F11 frontCamEstimateWhileTagsVisible(any in 1 s)=%b", frontBefore);
    out("F11 anyCamReportsEstimateAfterCamerasRemoved(any in 1 s)=%b (expect false)", anyAfter);
    out("F11 poseDriftTowardOldVisionPose2sAfterReset=%.3f m (expect ~0) pose=(%.2f,%.2f)", drift, p11.getX(), p11.getY());
    check("F11", frontBefore && !anyAfter && drift < 0.05);

    // ---------------- Fix 12: HeadToAngle on red / blue ----------------
    for (AllianceStationID st : new AllianceStationID[] { AllianceStationID.Red1, AllianceStationID.Blue1 }) {
      boolean red = st == AllianceStationID.Red1;
      String tag = red ? "RED" : "BLUE";
      neutralSticks();
      ds(false, false, st); sleep(0.6); // operator perspective re-applied while disabled
      ds(true, false, st); sleep(0.4);
      Pose2d start = red ? new Pose2d(12.0, 4.0, Rotation2d.k180deg) : new Pose2d(4.5, 4.0, Rotation2d.kZero);
      setPose(start);
      // default drive: stick forward
      axis(1, -0.4); sleep(0.6); axis(1, 0); sleep(0.5);
      double dxDefault = pose().getX() - start.getX();
      setPose(start);
      // hold RT (HeadToAngle 90) + stick forward
      axis(3, 1.0); axis(1, -0.4); sleep(0.6); axis(1, 0);
      double dxRT = pose().getX() - start.getX();
      sleep(2.4); // P=2 finishes ~1.9 s after RT press in sim; 3.0 s total gives margin
      double heading = pose().getRotation().getDegrees();
      // Still holding RT: HeadToAngle should have reached tolerance and finished by now.
      String cmdHoldingRT = onRobot(() -> dt.getCurrentCommand() == null ? "none" : dt.getCurrentCommand().getClass().getSimpleName());
      axis(3, 0); sleep(0.3);
      double expectHeading = red ? -90 : 90;
      double hErr = Math.abs(Rotation2d.fromDegrees(heading).minus(Rotation2d.fromDegrees(expectHeading)).getDegrees());
      out("F12 %s defaultDrive stickForward dx=%+.2f m", tag, dxDefault);
      out("F12 %s holdRT stickForward dx=%+.2f m (expect same sign as default)", tag, dxRT);
      check("F12 " + tag, Math.signum(dxDefault) == Math.signum(dxRT) && Math.abs(dxRT) > 0.1);
      // Fix 15: HeadToAngle settles within its 1.5 deg tolerance and finishes (was ~5 deg short).
      out("F15 %s holdRT 3.0s finalHeading=%.1f deg (target %.0f, err %.2f) drivetrainCommand=%s",
          tag, heading, expectHeading, hErr, cmdHoldingRT);
      check("F15 " + tag, hErr < 1.5 && !cmdHoldingRT.equals("HeadToAngle"));
    }

    // ---------------- Fix 13: DriveToPoseNew owns the drivetrain ----------------
    neutralSticks();
    ds(false, false, AllianceStationID.Blue1); sleep(0.6);
    ds(true, false, AllianceStationID.Blue1); sleep(0.4);
    Pose2d s13 = new Pose2d(5.5, 4.0, Rotation2d.kZero);
    Translation2d trench = new Translation2d(3.0, 7.411);
    setPose(s13);
    btn(5, true); sleep(0.6); // LB -> left trench
    String cur = onRobot(() -> dt.getCurrentCommand() == null ? "none" : dt.getCurrentCommand().getClass().getSimpleName());
    boolean defaultRunning = onRobot(() -> CommandScheduler.getInstance().isScheduled(dt.getDefaultCommand()));
    sleep(2.0);
    double d0 = s13.getTranslation().getDistance(trench), d1 = pose().getTranslation().getDistance(trench);
    btn(1, true); sleep(0.4); // A (TurnToHub; AimAndShoot since Fix 6) while LB still held
    String curAfterA = onRobot(() -> dt.getCurrentCommand() == null ? "none" : dt.getCurrentCommand().getClass().getSimpleName());
    boolean dtpRunning = SmartDashboard.getBoolean("DriveToPoseNew/Running", false);
    btn(1, false); btn(5, false); sleep(0.5);
    out("F13 whileLB drivetrainCommand=%s defaultDriveScheduled=%b", cur, defaultRunning);
    out("F13 distanceToTrench %.2f -> %.2f m after 2.6 s", d0, d1);
    out("F13 afterA drivetrainCommand=%s DriveToPoseNewStillRunning=%b", curAfterA, dtpRunning);
    check("F13", cur.equals("DriveToPoseNew") && !defaultRunning && d1 < d0 - 0.5
        && (curAfterA.equals("TurnToHub") || curAfterA.equals("AimAndShoot")) && !dtpRunning);

    // ---------------- Fix 14: path tracking with feedforwards ----------------
    neutralSticks();
    ds(false, true, AllianceStationID.Blue1); sleep(0.6);
    ds(true, true, AllianceStationID.Blue1); sleep(0.5);
    for (String name : new String[] { "CenterBack", "LeftDepotToShoot", "LeftNeutralSecond", "RightNeutralSecondShoot" }) {
      PathPlannerPath path = PathPlannerPath.fromPathFile(name);
      Pose2d startP = new Pose2d(path.getPathPoses().get(0).getTranslation(), path.getIdealStartingState().rotation());
      List<Pose2d> pp = path.getPathPoses();
      Pose2d endP = new Pose2d(pp.get(pp.size() - 1).getTranslation(), path.getGoalEndState().rotation());
      setPose(startP); sleep(0.3);
      synchronized (track) { track.clear(); }
      Command cmd = onRobot(() -> { Command c = AutoBuilder.followPath(path); CommandScheduler.getInstance().schedule(c); return c; });
      long t0 = System.nanoTime();
      sleep(0.2);
      while (onRobot(() -> CommandScheduler.getInstance().isScheduled(cmd)) && (System.nanoTime() - t0) < 20e9) sleep(0.05);
      double dur = (System.nanoTime() - t0) / 1e9;
      Pose2d endActual = pose();
      double endErr = endActual.getTranslation().getDistance(endP.getTranslation());
      double endHeadErr = Math.abs(endActual.getRotation().minus(endP.getRotation()).getDegrees());
      double mean, max = 0, sum = 0; int n;
      synchronized (track) { n = track.size(); for (double[] e : track) { sum += e[0]; max = Math.max(max, e[0]); } }
      mean = n == 0 ? Double.NaN : sum / n;
      out("F14 INFO %-24s dur=%.2fs trackErr mean=%.3f max=%.3f m | endErr=%.3f m heading=%.1f deg", name, dur, mean, max, endErr, endHeadErr);
      sleep(0.3);
    }

    shutdown();
    assertTrue(failures.isEmpty(), "Sim checks failed: " + failures);
  }
}
