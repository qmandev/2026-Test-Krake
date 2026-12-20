package frc.robot.commands.shooter;

import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.IntakeRoller;
import frc.robot.subsystems.Shooter;
import frc.robot.Constants;
import frc.robot.util.BallCounter;
import frc.robot.util.FeedGate;
import frc.robot.util.ShotLog;
import frc.robot.util.TunableShots;

/**
 * Prime and shoot with a fixed RPS value.
 * Use this for testing/fallback when pose-based AutoPower is not available or trusted.
 *
 * <p>The speed is a {@link DoubleSupplier} read in {@code initialize()} (Fix 8), so a
 * dashboard-tuned value takes effect the next time the command starts — no redeploy.
 */
public class PrimeAndShootFixed extends Command {
    private final Shooter shooter;
    private final IntakeRoller intake;
    private final DoubleSupplier speedSupplier; // In rotations per sec, read at start
    private double speed;
    private double primeTime = 1.0;
    private double shootTime = 5.0;
    private final Timer timer = new Timer();
    private FeedGate feedGate;
    /** Command-timer time when the feeder first ran; -1 = not yet (Fix 7). */
    private double firstFeedT = -1;

    public PrimeAndShootFixed(Shooter shooter, IntakeRoller intake, DoubleSupplier rps, double primeTime, double shootTime) {
        this.shooter = shooter;
        this.speedSupplier = rps;
        this.intake = intake;
        this.primeTime = primeTime;
        this.shootTime = shootTime;
        addRequirements(shooter, intake);
    }

    public PrimeAndShootFixed(Shooter shooter, IntakeRoller intake, double rps, double primeTime, double shootTime) {
        this(shooter, intake, () -> rps, primeTime, shootTime);
    }

    public PrimeAndShootFixed(Shooter shooter, IntakeRoller intake, double speed, double primeTime) {
        this(shooter, intake, speed, primeTime, 5.0);
    }

    public PrimeAndShootFixed(Shooter shooter, IntakeRoller intake, double speed) {
        this(shooter, intake, speed, 1.0, 5.0);
    }

    @Override
    public void initialize() {
        speed = speedSupplier.getAsDouble();
        System.out.println("PrimeAndShootFixed Command Initialized at " + speed + " RPS");
        ShotLog.recordShotStart(String.format(java.util.Locale.US, "PrimeAndShootFixed %.0f rps", speed));
        timer.reset();
        timer.start();
        feedGate = FeedGate.forPrimeTime(primeTime);
        feedGate.reset(0);
        firstFeedT = -1;
        shooter.setUpperPower(speed);
        // intake.rollerIn(30);
    }

    @Override
    public void execute() {
        // Fix 2: feed only while the flywheel is at speed (pauses during between-ball dips),
        // with fallbacks so an auto can't dead-stall — see FeedGate.
        if (feedGate.shouldFeed(timer.get(), shooter.isUpperAtSpeed())) {
            if (firstFeedT < 0) firstFeedT = timer.get();
            shooter.setLowerPower(TunableShots.fixedFeeder()); // Fix 8 tunable
        } else {
            shooter.stopLower();
        }
    }

    @Override
    public void end(boolean interrupted) {
        shooter.stopUpper();
        shooter.stopLower();
        intake.stopRoller();
        System.out.println("PrimeAndShootFixed Command Ended" + (interrupted ? " due to interruption." : "."));
    }

    @Override
    public boolean isFinished() {
        // Fix 7 shoot-until-empty: with a beam break installed, end once the feeder has run and
        // no ball has been seen for Constants.Sensors.ShootUntilEmptyTimeoutS. Without a sensor
        // this is always false, and primeTime + shootTime remains the (fallback) duration.
        if (firstFeedT >= 0 && BallCounter.shouldEndEarly(shooter.hasBallSensor(),
                timer.get() - firstFeedT, shooter.getTimeSinceLastBallSeconds(),
                Constants.Sensors.ShootUntilEmptyTimeoutS)) {
            return true;
        }
        return timer.get() > (primeTime + shootTime);
    }
}
