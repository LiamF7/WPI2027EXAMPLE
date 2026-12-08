package first.robot.auto;

import static org.wpilib.units.Units.Seconds;

import java.util.function.Supplier;

import org.wpilib.command3.Command;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;

import first.bearlib.util.BearFlip;
import first.robot.RobotState;
import first.robot.mechanisms.DriveSubsystem;
import first.robot.mechanisms.SuperState;
import frc.robot.lib.BLine.commands.FollowPath;
import frc.robot.lib.BLine.commands.FollowPath.Builder;
import frc.robot.lib.BLine.following.DriveType;
import frc.robot.lib.BLine.path.Path;
import lombok.Getter;

/**
 * Class for event triggers for autonomous, along with autonomous
 * initialization.
 */
public class Auton {

    private final SuperState superState;
    @Getter private final Builder pathBuilder;

    private static RobotState robotState = RobotState.getInstance();

    private final DriveSubsystem driveSubsystem;

    public Auton(SuperState superState, DriveSubsystem driveSubsystem) {
        this.superState = superState;
        
        // setup path builder
        pathBuilder = new Builder(DriveType.SWERVE, driveSubsystem, driveSubsystem::getPose, driveSubsystem::setPose,
                driveSubsystem::getChassisVelocities, driveSubsystem::setChassisVelocities, new PIDController(0, 0, 0),
                new PIDController(0, 0, 0), new PIDController(0, 0, 0))
                // checked each time a path starts, the alliance may not be known at boot
                .withShouldFlip(BearFlip::shouldFlip);

        registerEventTriggers();

        this.driveSubsystem = driveSubsystem;
    }

    /**
     * Gets a B-line {@link Path} from its name.
     * 
     * @param name The name of the B-line {@link Path}.
     * @return {@link Path}
     */
    public Path getPath(String name){
        return new Path(name);
    }

    /**
     * Registers the EventTrigger's for for auto.
     */
    private void registerEventTriggers() {
        FollowPath.registerEventTrigger("COLLECT", superState.setStateCommand(superState.COLLECT));
        FollowPath.registerEventTrigger("SCORE", superState.setStateCommand(superState.SCORE));
        FollowPath.registerEventTrigger("HOME", superState.setStateCommand(superState.NEUTRAL));
    }

    /**
     * Waits for a select number of seconds.
     * 
     * @param seconds The select number of seconds
     * @return {@link Command}
     */
    private Command waitCommand(double seconds){
        return Command.noRequirements(co->{
            co.wait(Seconds.of(seconds));
        }).named("Auto Wait Seconds " + seconds);
    }

    /**
     * Generates a B-line {@link Path} to a {@link Pose2d} "on the fly", and then follows it.
     * 
     * @param target The target pose of the generated path.
     * @return {@link Command}
     */
    public Command followPathTo(Supplier <Pose2d> target){
        // construct a path directly to target pose from current pose.
        Path generated = new Path(new Path.Waypoint(robotState.getRobotPose()), new Path.Waypoint(target.get()));
        return Command.requiring(driveSubsystem).executing(co->{
            co.await(pathBuilder.build(generated));
        }).named("B-line Follow Path " + target.get().toString());
    }
}
