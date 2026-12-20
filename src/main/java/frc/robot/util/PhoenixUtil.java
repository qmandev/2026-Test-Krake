package frc.robot.util;

import java.util.function.Supplier;

import com.ctre.phoenix6.StatusCode;

import edu.wpi.first.wpilibj.DriverStation;

/** Phoenix 6 helpers (PerformanceFix Fix 1). */
public final class PhoenixUtil {
    private PhoenixUtil() {}

    /**
     * Runs a Phoenix config call up to 5 times until it returns OK (config calls can fail
     * transiently on a busy CAN bus). Reports a failure to the Driver Station.
     *
     * @return true if the call eventually succeeded
     */
    public static boolean tryUntilOk(Supplier<StatusCode> configCall, String deviceName) {
        StatusCode last = StatusCode.OK;
        for (int i = 0; i < 5; i++) {
            last = configCall.get();
            if (last.isOK()) return true;
        }
        DriverStation.reportError("Config apply FAILED for " + deviceName + ": " + last, false);
        return false;
    }
}
