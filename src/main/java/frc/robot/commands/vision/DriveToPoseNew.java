package frc.robot.commands.vision;

import java.util.Set;
import java.util.function.Supplier;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathConstraints;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.WrapperCommand;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.Vision;

/**
 * Drives the robot to a target {@link Pose2d} using PathPlanner's on-the-fly
 * pathfinding ({@link AutoBuilder#pathfindToPose}).
 *
 * PathPlanner's AD* algorithm plans an obstacle-avoiding path from the robot's
 * current position to the target pose, then follows it with the holonomic
 * drive controller configured in {@link frc.robot.subsystems.CommandSwerveDrivetrain#configureAuto}.
 *
 * The pathfinding command is built fresh each time this command starts (via
 * {@link Commands#defer}), so the target supplier is evaluated at button press.
 * This command <b>requires the drivetrain</b>: while it runs, the default drive
 * command is suspended and any other drivetrain command (e.g. TurnToHub) interrupts it.
 * (Previously the inner command was driven by hand with no requirements, so the
 * default drive command kept issuing requests in parallel.)
 */
public class DriveToPoseNew extends WrapperCommand {

    // TODO: Tune these constraints on the real robot.
    private static final double MAX_VELOCITY_MPS        = 3.4;
    private static final double MAX_ACCEL_MPS2          = 3.0;
    private static final double MAX_ANGULAR_VEL_DEG_S   = 540.0;
    private static final double MAX_ANGULAR_ACCEL_DEG_S = 720.0;
    private static final double GOAL_END_VELOCITY_MPS   = 0.0;

    private static final PathConstraints CONSTRAINTS = new PathConstraints(
        MAX_VELOCITY_MPS,
        MAX_ACCEL_MPS2,
        Units.degreesToRadians(MAX_ANGULAR_VEL_DEG_S),
        Units.degreesToRadians(MAX_ANGULAR_ACCEL_DEG_S)
    );

    private final Vision vision;

    /**
     * @param drivetrain         The drivetrain; required for the duration of the command.
     * @param vision             The vision subsystem (pose estimation re-enabled on end).
     * @param targetPoseSupplier Supplier for the target {@link Pose2d}, evaluated once each
     *                           time the command starts.
     */
    public DriveToPoseNew(CommandSwerveDrivetrain drivetrain, Vision vision, Supplier<Pose2d> targetPoseSupplier) {
        super(Commands.defer(() -> buildPathfind(targetPoseSupplier.get()), Set.of(drivetrain)));
        this.vision = vision;
    }

    private static Command buildPathfind(Pose2d targetPose) {
        SmartDashboard.putString("DriveToPoseNew/Target Pose", targetPose.toString());
        System.out.println("DriveToPoseNew: pathfinding to " + targetPose);
        return AutoBuilder.pathfindToPose(targetPose, CONSTRAINTS, GOAL_END_VELOCITY_MPS);
    }

    @Override
    public void initialize() {
        // vision.setPoseEstimationEnabled(false);
        SmartDashboard.putBoolean("DriveToPoseNew/Running", true);
        super.initialize();
    }

    @Override
    public void end(boolean interrupted) {
        super.end(interrupted);
        vision.setPoseEstimationEnabled(true);
        SmartDashboard.putBoolean("DriveToPoseNew/Running", false);
        System.out.println("DriveToPoseNew: ended. Interrupted=" + interrupted);
    }
}
