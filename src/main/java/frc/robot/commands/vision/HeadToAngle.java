package frc.robot.commands.vision;

import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;

/**
 * Snaps the robot to {@code degree} relative to the driver's forward direction
 * (operator perspective: 0° = away from your own driver station on either alliance)
 * while allowing full driver translation in the same perspective as the default drive.
 *
 * Finishes as soon as the heading error drops below {@link #HEADING_TOLERANCE_DEG},
 * at which point the drivetrain's default drive command naturally takes over.
 * Pair with {@code .withTimeout()} in RobotContainer as a safety fallback.
 */
public class HeadToAngle extends Command {

    private static final double HEADING_TOLERANCE_DEG = 1.5;

    private final CommandSwerveDrivetrain drivetrain;
    private final DoubleSupplier velocityX;
    private final DoubleSupplier velocityY;

    private final SwerveRequest.FieldCentricFacingAngle drive;

    /** Target heading relative to the operator's forward (what the request consumes). */
    private final Rotation2d operatorRelativeHeading;

    private double degree;

    public HeadToAngle(double degree,CommandSwerveDrivetrain drivetrain,
                         DoubleSupplier velocityX, DoubleSupplier velocityY,
                         double maxSpeed, double maxAngularRate) {
        this.drivetrain = drivetrain;
        this.velocityX = velocityX;
        this.velocityY = velocityY;
        this.degree = degree;
        this.operatorRelativeHeading = Rotation2d.fromDegrees(degree);


        this.drive = new SwerveRequest.FieldCentricFacingAngle()
                .withDeadband(maxSpeed * 0.1)
                .withRotationalDeadband(0)
                .withDriveRequestType(DriveRequestType.OpenLoopVoltage)
                .withMaxAbsRotationalRate(RotationsPerSecond.of(0.75).in(RadiansPerSecond))
                // OperatorPerspective so stick translation matches the default drive command on
                // both alliances (BlueAlliance here inverted translation on red). In this mode
                // Phoenix rotates TargetDirection by the operator forward direction internally.
                .withForwardPerspective(SwerveRequest.ForwardPerspectiveValue.OperatorPerspective);

        drive.HeadingController.setPID(2, 0.0, 0.0);
        drive.HeadingController.enableContinuousInput(-Math.PI, Math.PI);

        addRequirements(drivetrain);
    }

    @Override
    public void initialize() {
        // No alliance flip needed: with OperatorPerspective the request applies the
        // operator forward direction (0° blue, 180° red) to TargetDirection itself.
    }

    @Override
    public void execute() {
        drivetrain.setControl(
            drive.withVelocityX(velocityX.getAsDouble())
                 .withVelocityY(velocityY.getAsDouble())
                 .withTargetDirection(operatorRelativeHeading)
        );
    }

    @Override
    public boolean isFinished() {
        // Compare in the field (blue-origin) frame, matching what the request actually targets.
        Rotation2d fieldTarget = operatorRelativeHeading.rotateBy(drivetrain.getOperatorForwardDirection());
        double errorDeg = Math.abs(
            fieldTarget.minus(drivetrain.getState().Pose.getRotation()).getDegrees()
        );
        return errorDeg < HEADING_TOLERANCE_DEG;
    }

    @Override
    public void end(boolean interrupted) {
        // Nothing to clean up — default command resumes automatically
    }
}
