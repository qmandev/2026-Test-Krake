package frc.robot.util;

import edu.wpi.first.wpilibj.Preferences;

/**
 * Live-tunable shot speeds (PerformanceFix Fix 8), all in flywheel/feeder <b>rotations per
 * second</b>.
 *
 * <p>Stored as WPILib {@link Preferences}: edit them under NetworkTables {@code Preferences/Shots/}
 * from Shuffleboard / Elastic. Values persist on the roboRIO across reboots and redeploys.
 *
 * <p><b>Read-at-start rule:</b> callers read these when a command starts (or when a button is
 * pressed), never once at construction — NamedCommands and bindings are constructed at boot and
 * would otherwise freeze the boot-time value.
 *
 * <p><b>Defaults only apply when a key is absent.</b> Once a key exists on the RIO, changing the
 * default here does nothing for that robot — change the value from the dashboard, or delete the
 * key to fall back to the new default.
 */
public final class TunableShots {
    private TunableShots() {}

    private static final String AUTONOMOUS = "Shots/AutonomousRPS";
    private static final String TRENCH = "Shots/TrenchRPS";
    private static final String SWIPE = "Shots/SwipeRPS";
    private static final String CENTER = "Shots/CenterRPS";
    private static final String TELEOP_SCORE = "Shots/TeleopScoreRPS";
    private static final String TELEOP_PASS = "Shots/TeleopPassRPS";
    private static final String FEEDER = "Shots/FeederRPS";
    private static final String FIXED_FEEDER = "Shots/FixedFeederRPS";

    // Defaults = the values that were hard-coded before Fix 8 (behavior unchanged).
    public static final double DEFAULT_AUTONOMOUS = 55;
    public static final double DEFAULT_TRENCH = 60;
    public static final double DEFAULT_SWIPE = 65;
    public static final double DEFAULT_CENTER = 54;
    public static final double DEFAULT_TELEOP_SCORE = 50;
    public static final double DEFAULT_TELEOP_PASS = 75;
    /** Feeder speed for PrimeAndShoot (pose-based) and the driver-1 LT feed. */
    public static final double DEFAULT_FEEDER = 80;
    /** Feeder speed for PrimeAndShootFixed (all fixed-power autos) — was 90, kept separate. */
    public static final double DEFAULT_FIXED_FEEDER = 90;

    static {
        Preferences.initDouble(AUTONOMOUS, DEFAULT_AUTONOMOUS);
        Preferences.initDouble(TRENCH, DEFAULT_TRENCH);
        Preferences.initDouble(SWIPE, DEFAULT_SWIPE);
        Preferences.initDouble(CENTER, DEFAULT_CENTER);
        Preferences.initDouble(TELEOP_SCORE, DEFAULT_TELEOP_SCORE);
        Preferences.initDouble(TELEOP_PASS, DEFAULT_TELEOP_PASS);
        Preferences.initDouble(FEEDER, DEFAULT_FEEDER);
        Preferences.initDouble(FIXED_FEEDER, DEFAULT_FIXED_FEEDER);
    }

    /** Forces the static initializer so the keys appear on the dashboard at boot. */
    public static void init() {}

    public static double autonomous()  { return Preferences.getDouble(AUTONOMOUS, DEFAULT_AUTONOMOUS); }
    public static double trench()      { return Preferences.getDouble(TRENCH, DEFAULT_TRENCH); }
    public static double swipe()       { return Preferences.getDouble(SWIPE, DEFAULT_SWIPE); }
    public static double center()      { return Preferences.getDouble(CENTER, DEFAULT_CENTER); }
    public static double teleopScore() { return Preferences.getDouble(TELEOP_SCORE, DEFAULT_TELEOP_SCORE); }
    public static double teleopPass()  { return Preferences.getDouble(TELEOP_PASS, DEFAULT_TELEOP_PASS); }
    public static double feeder()      { return Preferences.getDouble(FEEDER, DEFAULT_FEEDER); }
    public static double fixedFeeder() { return Preferences.getDouble(FIXED_FEEDER, DEFAULT_FIXED_FEEDER); }
}
