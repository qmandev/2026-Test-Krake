package frc.robot.util;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.function.Supplier;

import com.ctre.phoenix6.SignalLogger;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.commands.vision.TagUtil;

/**
 * Records where the robot thinks it is each time a shoot command starts (Fix 5 test prep).
 *
 * <p>On test day, compare {@code ShotLog/Entries} (odometry + vision distance to the hub
 * front-center tag, the same target AutoPower uses) with a tape measure at each auto shot stop.
 * Cleared at the start of each auto. Also written to the CTRE SignalLogger (.hoot) as
 * {@code ShotLog/DistanceM}.
 */
public final class ShotLog {
    private ShotLog() {}

    private static final int MAX_ENTRIES = 30;
    private static final List<String> entries = new ArrayList<>();
    private static Supplier<Pose2d> poseSupplier = null;

    /** Wire once at boot (RobotContainer). */
    public static void setPoseSupplier(Supplier<Pose2d> supplier) {
        poseSupplier = supplier;
    }

    public static void clear() {
        entries.clear();
        SmartDashboard.putStringArray("ShotLog/Entries", new String[0]);
    }

    /** Call from a shoot command's initialize(). */
    public static void recordShotStart(String what) {
        if (poseSupplier == null) return;
        Pose2d p = poseSupplier.get();
        double dist = p.getTranslation().getDistance(TagUtil.getHubFrontCenterTagTranslation());
        String mode = DriverStation.isAutonomous() ? "AUTO" : "TELEOP";
        String e = String.format(Locale.US, "#%d %s t=%.1fs %s | pose (%.2f, %.2f, %.0f°) | dist %.2f m",
            entries.size() + 1, mode, DriverStation.getMatchTime(), what,
            p.getX(), p.getY(), p.getRotation().getDegrees(), dist);
        if (entries.size() < MAX_ENTRIES) entries.add(e);
        SmartDashboard.putStringArray("ShotLog/Entries", entries.toArray(new String[0]));
        SmartDashboard.putNumber("ShotLog/Last Distance (m)", dist);
        SmartDashboard.putString("ShotLog/Last", e);
        SignalLogger.writeDouble("ShotLog/DistanceM", dist, "m");
        System.out.println("[ShotLog] " + e + " @fpga " + Timer.getFPGATimestamp());
    }
}
