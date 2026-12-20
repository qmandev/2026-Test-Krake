package frc.robot.commands.shooter;
import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.IntakeRoller;
import frc.robot.subsystems.Shooter;

public class AutoPrime extends Command {
    private final Shooter shooter;
    private final IntakeRoller roller;
    private final DoubleSupplier speedRps;
    private final Timer timer = new Timer();

    /**
     * Runs the intake roller and spins up the flywheel for auto, while driving to a shooting
     * position (PerformanceFix Fix 3 — previously only the roller ran, so every shooting stop
     * paid full flywheel spin-up).
     * Does not stop on its own, use with race condition.
     *
     * <p>Requires only the roller (Fix 4), not the shooter: it sets the flywheel once in
     * {@code initialize()} and never needs exclusive ownership of it.
     *
     * @param shooter  shooter subsystem (flywheel is set, not required)
     * @param roller   intake roller (required)
     * @param speedRps flywheel speed in RPS, read when the command starts; {@code <= 0} = roller only
     */
    public AutoPrime(Shooter shooter, IntakeRoller roller, DoubleSupplier speedRps) {
        this.shooter = shooter;
        this.roller = roller;
        this.speedRps = speedRps;
        addRequirements(roller);
    }

    /** Roller only, flywheel untouched (the pre-Fix-3 behavior). */
    public AutoPrime(Shooter shooter, IntakeRoller roller) {
        this(shooter, roller, () -> 0);
    }

    @Override
    public void initialize() {
        timer.reset();
        timer.start();
        System.out.println("Prime Command Initialized");
        roller.rollerIn(70);
        double rps = speedRps.getAsDouble();
        if (rps > 0) {
            shooter.setUpperPower(rps);
        }
    }

    @Override
    public void execute() {
    }

    @Override
    public void end(boolean interrupted) {
        // Deliberately do NOT stop the flywheel: AutoPrime is raced against the path, and the
        // PrimeAndShoot* command that follows takes over an already-spinning wheel (it stops the
        // flywheel in its own end()). The roller is likewise left to the next command.
        System.out.println("Auto Prime Command Ended" + (interrupted ? " due to interruption." : "."));
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
