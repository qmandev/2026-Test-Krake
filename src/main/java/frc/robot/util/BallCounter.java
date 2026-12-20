package frc.robot.util;

/**
 * Pure logic for the feeder beam break (PerformanceFix Fix 7): counts balls that leave the beam
 * while the feeder runs, and tracks how long since a ball was last seen. Unit-tested; the
 * hardware read lives in {@code Shooter}.
 */
public final class BallCounter {
    private boolean lastHasBall = false;
    private int ballsShot = 0;
    private double lastBallSeenS;
    private double lastFeedingS = Double.NEGATIVE_INFINITY;
    /**
     * A ball leaving the beam counts as a shot if the feeder ran within this window. This covers
     * a ball coasting out just after the Fix 2 at-speed gate paused the feeder.
     */
    public static final double FEED_GRACE_S = 0.25;

    public BallCounter(double nowS) {
        lastBallSeenS = nowS;
    }

    /**
     * Call once per loop.
     *
     * @param hasBall  a ball is blocking the beam right now
     * @param feeding  the feeder is commanded to run
     */
    public void update(double nowS, boolean hasBall, boolean feeding) {
        if (hasBall) {
            lastBallSeenS = nowS;
        }
        if (feeding) {
            lastFeedingS = nowS;
        }
        boolean feederRecentlyOn = nowS - lastFeedingS <= FEED_GRACE_S;
        if (lastHasBall && !hasBall && feederRecentlyOn) {   // a ball just left the beam: shot
            ballsShot++;
            lastBallSeenS = nowS;
        }
        lastHasBall = hasBall;
    }

    public int getBallsShot() {
        return ballsShot;
    }

    public double getTimeSinceLastBall(double nowS) {
        return nowS - lastBallSeenS;
    }

    /**
     * Shoot-until-empty early exit. True once the feeder has been running for more than
     * {@code emptyTimeoutS} and no ball has been seen at the beam for {@code emptyTimeoutS}.
     *
     * <p>Deviation from the plan: the plan measured from {@code primeTime + 0.5} on the command
     * timer. With the Fix 2 at-speed gate, the feeder may start later than primeTime (fallback
     * at 2 × primeTime), which could end the command before a single ball was fed. This version
     * measures from when feeding actually began.
     */
    public static boolean shouldEndEarly(boolean hasSensor, double feedingForS,
                                         double timeSinceLastBallS, double emptyTimeoutS) {
        return hasSensor && feedingForS > emptyTimeoutS && timeSinceLastBallS > emptyTimeoutS;
    }
}
