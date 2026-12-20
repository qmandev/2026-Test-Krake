package frc.robot.commands.intake;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.IntakeArm;

/**
 * Jiggles the intake arm back and forth between two setpoints.
 * Default setpoints come from Constants.Arm.
 */
public class ArmUpAndDown extends Command {
    private final IntakeArm intake;
    private final Timer timer = new Timer();
    private final double highRotations;
    private final double lowRotations;
    private final double intervalSeconds;

    private double currentTarget;

    /**
     * @param intake intake subsystem
     * @param intervalSeconds time between toggles
     * @param highRotations upper setpoint (rotations)
     * @param lowRotations lower setpoint (rotations)
     */
    public ArmUpAndDown(IntakeArm intake, double intervalSeconds, double highRotations, double lowRotations) {
        this.intake = intake;
        this.intervalSeconds = intervalSeconds;
        this.highRotations = highRotations;
        this.lowRotations = lowRotations;
        // Fix 4: require the arm so ArmToSetpoint (POV up/down, ArmDown) and this command
        // interrupt each other instead of fighting over the motor.
        addRequirements(intake);
    }

    /**
     * Uses default values from Constants.Arm.
     * This is counter intuitive. High = down, Low = up
     */
    public ArmUpAndDown(IntakeArm intake) {
        this(
            intake,
            Constants.Arm.UpAndDownIntervalSeconds,
            Constants.Arm.UpAndDownHighRotations,
            Constants.Arm.UpAndDownLowRotations
        );
    }


    @Override
    public void initialize() {
        currentTarget = highRotations;
        intake.setArmPosition(currentTarget);
        timer.restart();
    }

    @Override
    public void execute() {
        if (timer.hasElapsed(intervalSeconds)) {
            currentTarget = (currentTarget == highRotations) ? lowRotations : highRotations;
            intake.setArmPosition(currentTarget);
            timer.restart();
        }
    }

    @Override
    public boolean isFinished() {
        // Runs until interrupted (e.g., button released)
        return false;
    }

    @Override
    public void end(boolean interrupted) {
        intake.setArmPosition(Constants.Arm.DownSetpointRotations);
    }
}
