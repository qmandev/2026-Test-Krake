package frc.robot.commands.shooter;

import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.commands.vision.TagUtil;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.IntakeRoller;
import frc.robot.subsystems.Shooter;
import frc.robot.util.TunableShots;

/**
 * Hold-to-score (PerformanceFix Fix 6). Aims at the hub while the driver keeps translation,
 * spins the flywheel from the pose distance, and feeds automatically once the heading AND the
 * flywheel are within tolerance. Replaces the three-input sequence: driver-1 A (aim),
 * driver-2 X/B/Y (power), driver-1 LT (feed).
 *
 * <p>Differences from the plan's draft, each from an earlier fix:
 * <ul>
 *   <li>Heading is commanded operator-relative via {@code getOperatorForwardDirection()}, and
 *       the error is computed in the field frame. The draft's red {@code +180°} made the error
 *       read about 180° on red (the Fix 12 / TurnToHub caveat).</li>
 *   <li>{@code DriveRequestType.Velocity}: open-loop FieldCentricFacingAngle stalls about 2–4°
 *       short of target (Fix 15). That would sit right on this command's 2° feed tolerance.</li>
 *   <li>Power uses the distance to the hub front-center tag, the same target as AutoPower and
 *       PrimeAndShoot that {@code Shooter.getAutoPower} was fitted with. Aim uses the hub center,
 *       like TurnToHub.</li>
 *   <li>Feed hysteresis: start feeding under 2° error, keep feeding until 3°, so the feeder
 *       doesn't chatter at the edge. Both are dashboard-tunable (TunableShots).</li>
 * </ul>
 */
public class AimAndShoot extends Command {
    private static final double ROLLER_FEED_PERCENT = 70;

    private final CommandSwerveDrivetrain drivetrain;
    private final Shooter shooter;
    private final IntakeRoller roller;
    private final DoubleSupplier velocityX, velocityY;
    private final SwerveRequest.FieldCentricFacingAngle drive;

    private Translation2d aimTarget;
    private Translation2d powerTarget;
    private boolean feeding;

    public AimAndShoot(CommandSwerveDrivetrain drivetrain, Shooter shooter, IntakeRoller roller,
                       DoubleSupplier velocityX, DoubleSupplier velocityY, double maxSpeed) {
        this.drivetrain = drivetrain;
        this.shooter = shooter;
        this.roller = roller;
        this.velocityX = velocityX;
        this.velocityY = velocityY;

        drive = new SwerveRequest.FieldCentricFacingAngle()
            .withDeadband(maxSpeed * 0.1)
            .withRotationalDeadband(0)
            .withDriveRequestType(DriveRequestType.Velocity)   // Fix 15: no stall short of target
            .withForwardPerspective(SwerveRequest.ForwardPerspectiveValue.OperatorPerspective);
        drive.HeadingController.setPID(4.0, 0.0, 0.1);   // same gains as TurnToHub
        drive.HeadingController.enableContinuousInput(-Math.PI, Math.PI);

        addRequirements(drivetrain, shooter, roller);
    }

    @Override
    public void initialize() {
        // Alliance-dependent targets: resolve at start, not at construction.
        aimTarget = TagUtil.getHubCenterTranslation();
        powerTarget = TagUtil.getHubFrontCenterTagTranslation();
        feeding = false;
        SmartDashboard.putBoolean("AimAndShoot/Enabled", true);
    }

    @Override
    public void execute() {
        Pose2d pose = drivetrain.getPose();

        // --- aim ---
        Rotation2d fieldHeading = new Rotation2d(
            aimTarget.getX() - pose.getX(), aimTarget.getY() - pose.getY());
        drivetrain.setControl(
            drive.withVelocityX(velocityX.getAsDouble())
                 .withVelocityY(velocityY.getAsDouble())
                 .withTargetDirection(fieldHeading.minus(drivetrain.getOperatorForwardDirection())));

        // --- power ---
        double distance = pose.getTranslation().getDistance(powerTarget);
        shooter.autoPower(distance);

        // --- feed gate ---
        double headingErrDeg = Math.abs(fieldHeading.minus(pose.getRotation()).getDegrees());
        // Tolerances are live-tunable: Preferences/Shots/AimStartTolDeg (2.0), AimHoldTolDeg (3.0).
        boolean aimed = headingErrDeg < (feeding ? TunableShots.aimHoldTolDeg() : TunableShots.aimStartTolDeg());
        feeding = aimed && shooter.isUpperAtSpeed();
        SmartDashboard.putNumber("AimAndShoot/Heading Error (deg)", headingErrDeg);
        SmartDashboard.putNumber("AimAndShoot/Distance (m)", distance);
        SmartDashboard.putBoolean("AimAndShoot/Aimed", aimed);
        SmartDashboard.putBoolean("AimAndShoot/Ready", feeding);
        if (feeding) {
            shooter.setLowerPower(TunableShots.feeder());
            roller.rollerIn(ROLLER_FEED_PERCENT);
        } else {
            shooter.stopLower();
            roller.stopRoller();
        }
    }

    @Override
    public void end(boolean interrupted) {
        shooter.stopUpper();
        shooter.stopLower();
        roller.stopRoller();
        SmartDashboard.putBoolean("AimAndShoot/Enabled", false);
        SmartDashboard.putBoolean("AimAndShoot/Ready", false);
        SmartDashboard.putBoolean("AimAndShoot/Aimed", false);
    }

    @Override
    public boolean isFinished() {
        return false;   // hold-to-run
    }
}
