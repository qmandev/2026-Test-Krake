package frc.robot.subsystems;

import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

/**
 * Intake roller: one TalonFX, open-loop duty cycle.
 *
 * <p>Split out of the former {@code Intake} subsystem (PerformanceFix Fix 4); see
 * {@link IntakeArm}. Behavior, CAN ID and dashboard keys are unchanged.
 *
 * <p>Note: the {@code rps} parameters are historical names — the value is sent as
 * <b>duty cycle percent</b> ({@code rps/100}), not closed-loop velocity.
 */
public class IntakeRoller extends SubsystemBase {

    public TalonFX rollerMotor;

    private final VelocityVoltage m_velocity = new VelocityVoltage(0);

    public IntakeRoller() {
        rollerMotor = new TalonFX(Constants.Motors.IntakeRoller);

        // ------------------------------------------------------------------
        // Roller configuration
        // ------------------------------------------------------------------
        var rollerConfig = new Slot0Configs();
        rollerConfig.kP = 0.1;
        rollerConfig.kV = 0.1;
        // rollerMotor.getConfigurator().apply(rollerConfig);

        SmartDashboard.putBoolean("Intake/Roller In", false);
        SmartDashboard.putBoolean("Intake/Roller Out", false);
    }

    // ------------------------------------------------------------------
    // Roller control
    // ------------------------------------------------------------------

    public void rollerIn(double rps) {
        rollerMotor.setControl(new DutyCycleOut(rps/100));
        // rollerMotor.set(rps/100);
        // rollerMotor.setControl(m_velocity.withVelocity(rps));
        SmartDashboard.putBoolean("Intake/Roller In", true);
        SmartDashboard.putBoolean("Intake/Roller Out", false);
    }

    public void rollerOut(double rps) {
        rollerMotor.setControl(new DutyCycleOut(-rps/100));
        // rollerMotor.setControl(m_velocity.withVelocity(-rps));
        SmartDashboard.putBoolean("Intake/Roller In", false);
        SmartDashboard.putBoolean("Intake/Roller Out", true);
    }

    public void stopRoller() {
        rollerMotor.stopMotor();
        SmartDashboard.putBoolean("Intake/Roller In", false);
        SmartDashboard.putBoolean("Intake/Roller Out", false);
    }

    // ------------------------------------------------------------------
    // Periodic
    // ------------------------------------------------------------------

    @Override
    public void periodic() {
        SmartDashboard.putNumber("Intake/Roller Power", rollerMotor.get());
        SmartDashboard.putNumber("Intake/Roller Velocity (rps)", rollerMotor.getVelocity().getValueAsDouble());
        SmartDashboard.putBoolean("Intake/Roller Overheating", rollerMotor.getFault_DeviceTemp().getValue());
        SmartDashboard.putNumber("Intake/Roller Supply Current (A)", rollerMotor.getSupplyCurrent().getValueAsDouble());
    }
}
