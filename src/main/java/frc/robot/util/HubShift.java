package frc.robot.util;

import java.util.Optional;

import edu.wpi.first.wpilibj.DriverStation;

/** 2026 REBUILT hub-active logic (PerformanceFix Fix 10). Pure function, unit-tested. */
public final class HubShift {
    private HubShift() {}

    /**
     * True if OUR hub is active (scoring counts) at the given teleop match time.
     *
     * <p>The game-specific message ("B"/"R") names the alliance that won AUTO. That alliance's hub
     * is INACTIVE in Shift 1, and the two hubs alternate every shift (Shifts 1–4 =
     * 130–105–80–55–30 s remaining). Both hubs are active in the Transition shift (> 130 s) and
     * Endgame (≤ 30 s). Unknown data defaults to ACTIVE: no game message yet (it is "" during AUTO),
     * no alliance, or matchTime = -1 (no FMS / practice timer).
     *
     * <p>Display/strategy only. Do NOT gate the shooter on this: the referees and HUB lights are
     * ground truth.
     */
    public static boolean isOurHubActive(String gameMessage, Optional<DriverStation.Alliance> alliance, double matchTime) {
        boolean known = ("B".equals(gameMessage) || "R".equals(gameMessage)) && alliance.isPresent() && matchTime >= 0;
        if (!known || matchTime > 130 || matchTime <= 30) {
            return true;
        }
        int shift = (matchTime > 105) ? 1 : (matchTime > 80) ? 2 : (matchTime > 55) ? 3 : 4;
        boolean weWonAuto = (alliance.get() == DriverStation.Alliance.Blue) == "B".equals(gameMessage);
        // auto winner sits out odd shifts (1, 3); auto loser sits out even shifts (2, 4)
        return weWonAuto != (shift % 2 == 1);
    }
}
