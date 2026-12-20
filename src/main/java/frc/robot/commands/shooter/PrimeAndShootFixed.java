package frc.robot.commands.shooter;

import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.IntakeRoller;
import frc.robot.subsystems.Shooter;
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
        timer.reset();
        timer.start();
        shooter.setUpperPower(speed);
        // intake.rollerIn(30);
    }

    @Override
    public void execute() {
        if (timer.get() > primeTime) {
            shooter.setLowerPower(TunableShots.fixedFeeder()); // Fix 8: was hard-coded 90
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
        return timer.get() > (primeTime + shootTime);
    }
}
