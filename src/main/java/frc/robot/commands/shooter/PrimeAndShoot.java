package frc.robot.commands.shooter;

import java.util.function.Supplier;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.IntakeRoller;
import frc.robot.subsystems.Shooter;
import frc.robot.Constants;
import frc.robot.util.BallCounter;
import frc.robot.util.FeedGate;
import frc.robot.util.ShotLog;
import frc.robot.util.TunableShots;

public class PrimeAndShoot extends Command {
    private final Shooter shooter;
    private final IntakeRoller intake;
    private final Supplier<Pose2d> robotPose;
    private final Supplier<Translation2d> targetTranslation;
    private double primeTime = 1.0;
    private double shootTime = 5.0;
    private final Timer timer = new Timer();
    private FeedGate feedGate;
    /** Command-timer time when the feeder first ran; -1 = not yet (Fix 7). */
    private double firstFeedT = -1;

    public PrimeAndShoot(Shooter shooter, IntakeRoller intake, Supplier<Pose2d> robotPose, Supplier<Translation2d> targetTranslation, double primeTime, double shootTime) {
        this.shooter = shooter;
        this.intake = intake;
        this.robotPose = robotPose;
        this.targetTranslation = targetTranslation;
        this.primeTime = primeTime;
        this.shootTime = shootTime;
        // Fix 4: own the flywheel/feeder and roller so the driver-2 cancel (A) can interrupt this
        // command and concurrent commands can't fight over those motors.
        addRequirements(shooter, intake);
    }

    public PrimeAndShoot(Shooter shooter, IntakeRoller intake, Supplier<Pose2d> robotPose, Supplier<Translation2d> targetTranslation, double primeTime) {
        this(shooter, intake, robotPose, targetTranslation, primeTime, 5.0);
    }

    public PrimeAndShoot(Shooter shooter, IntakeRoller intake, Supplier<Pose2d> robotPose, Supplier<Translation2d> targetTranslation) {
        this(shooter, intake, robotPose, targetTranslation, 1.0, 5.0);
    }

    @Override
    public void initialize() {
        System.out.println("Prime And Shoot Command Initialized");
        ShotLog.recordShotStart("PrimeAndShoot (pose-based)");
        timer.reset();
        timer.start();
        feedGate = FeedGate.forPrimeTime(primeTime);
        feedGate.reset(0);
        firstFeedT = -1;
        double distance = robotPose.get().getTranslation().getDistance(targetTranslation.get());
        shooter.autoPower(distance); // Initial spin-up
        intake.rollerIn(70);
    }

    @Override
    public void execute() {
        double distance = robotPose.get().getTranslation().getDistance(targetTranslation.get());
        shooter.autoPower(distance); // Continuously update flywheel speed as distance changes

        // Fix 2: feed only while the flywheel is at speed (pauses during between-ball dips),
        // with fallbacks so an auto can't dead-stall — see FeedGate.
        if (feedGate.shouldFeed(timer.get(), shooter.isUpperAtSpeed())) {
            if (firstFeedT < 0) firstFeedT = timer.get();
            shooter.setLowerPower(TunableShots.feeder()); // Fix 8 tunable
        } else {
            shooter.stopLower();
        }
    }

    @Override
    public void end(boolean interrupted) {
        shooter.stopUpper();
        shooter.stopLower();
        intake.stopRoller();
        System.out.println("Prime And Shoot Command Ended" + (interrupted ? " due to interruption." : "."));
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

