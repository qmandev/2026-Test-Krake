package frc.robot.util;

/**
 * Decides when a shoot command may run the feeder (PerformanceFix Fix 2).
 *
 * <p>Feeds only while the flywheel is at speed, so the feeder pauses during the between-ball
 * velocity dips. That pause is the main accuracy gain. Two fallbacks keep an auto from stalling if
 * the at-speed check never passes (e.g. tolerance too tight on a real robot):
 * <ul>
 *   <li><b>initial:</b> if the wheel has never been at speed, feed anyway after
 *       {@code initialFallbackS} from the start;</li>
 *   <li><b>recovery:</b> once it has been at speed, feed anyway if it stays out of tolerance
 *       for longer than {@code recoveryFallbackS}.</li>
 * </ul>
 * Deviation from the original plan text: there, the fallback became permanently true after
 * 2 × primeTime, which disabled the between-ball pause for the rest of the shot window.
 */
public final class FeedGate {
    private final double minPrimeS;
    private final double initialFallbackS;
    private final double recoveryFallbackS;

    private double startT;
    private double lastAtSpeedT;
    private boolean everAtSpeed;

    /**
     * @param minPrimeS         never feed before this long after start
     * @param initialFallbackS  feed anyway after this long if never at speed
     * @param recoveryFallbackS feed anyway after this long out of tolerance once at speed
     */
    public FeedGate(double minPrimeS, double initialFallbackS, double recoveryFallbackS) {
        this.minPrimeS = minPrimeS;
        this.initialFallbackS = initialFallbackS;
        this.recoveryFallbackS = recoveryFallbackS;
    }

    /** Gate used by PrimeAndShoot / PrimeAndShootFixed: min 0.5 × prime, fallback 2 × prime, recovery 0.5 s. */
    public static FeedGate forPrimeTime(double primeTimeS) {
        return new FeedGate(0.5 * primeTimeS, 2.0 * primeTimeS, 0.5);
    }

    public void reset(double nowS) {
        startT = nowS;
        lastAtSpeedT = nowS;
        everAtSpeed = false;
    }

    /** @return true if the feeder should run this loop. */
    public boolean shouldFeed(double nowS, boolean atSpeed) {
        if (atSpeed) {
            lastAtSpeedT = nowS;
            everAtSpeed = true;
        }
        if (nowS - startT < minPrimeS) return false;
        if (atSpeed) return true;
        double outOfTolerance = nowS - lastAtSpeedT;
        return outOfTolerance > (everAtSpeed ? recoveryFallbackS : initialFallbackS);
    }
}
