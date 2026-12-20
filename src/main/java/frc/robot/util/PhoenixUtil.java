package frc.robot.util;

import java.util.function.Supplier;

import com.ctre.phoenix6.StatusCode;

import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.Constants;

/** Phoenix 6 helpers (PerformanceFix Fix 1). */
public final class PhoenixUtil {
    private PhoenixUtil() {}

    /**
     * True if code-side TalonFX configs should be applied (Fix 1): requires
     * {@code Constants.Motors.ApplyCodeConfigs} AND {@code InversionFromSnapshot}. If configs are
     * requested but the inversion values are still placeholders, this reports an error to the DS
     * and returns false, so motors are never reset to a guessed direction.
     */
    public static boolean codeConfigsEnabled(String subsystem) {
        if (!Constants.Motors.ApplyCodeConfigs) return false;
        if (!Constants.Motors.InversionFromSnapshot) {
            DriverStation.reportError(subsystem + ": ApplyCodeConfigs is true but InversionFromSnapshot is false"
                + " — per-motor inversion not copied from the Tuner X snapshot yet. NOT applying configs.", false);
            return false;
        }
        return true;
    }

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
