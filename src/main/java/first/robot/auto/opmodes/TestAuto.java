package first.robot.auto.opmodes;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.OpMode;

import first.robot.Robot;

@Autonomous(name = "Test")
public class TestAuto implements OpMode {

    private final Command routine;

    public TestAuto(Robot robot) {
        this.routine = robot.auton.getPathBuilder().build(robot.auton.getPath("test"));
    }

    @Override
    public void start() {
        Scheduler.getDefault().schedule(routine);
    }

    @Override
    public void end(){
        Scheduler.getDefault().cancel(routine);
    }
}
