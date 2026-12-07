package first.robot.mechanisms.elevator.climber;

import org.wpilib.command3.Command;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import first.bearlib.BearMechanism;
import first.bearlib.bearstate.BearMachine;
import first.bearlib.bearstate.State;
import lombok.Getter;

public class Climber extends BearMechanism {

    private final double GEAR_RATIO = 2.0;

    private final TelemetryTable table = Telemetry.getTable("Climber");

    @Getter
    private final BearMachine state = new BearMachine();

    // public final State HOME = state.addState("HOME", this.goToSetpoint(Setpoint.HOME));
    // public final State OUT = state.addState("OUT", this.goToSetpoint(Setpoint.OUT));

    // public enum Setpoint{
    // HOME(Rotations.of(0.0).in(Rotations)),
    // OUT(Rotations.of(8.0).in(Rotations));
    // }

    public Climber() {
        super("Climber", 2, new CANBus("Default Name"));

        neutralMode(NeutralModeValue.Brake);
        inverted(InvertedValue.Clockwise_Positive);
        forwardSoftLimit(0.25);
        reverseSoftLimit(-0.01);
        sensorToMechanismRatio(GEAR_RATIO);
        kP(0);
        kI(0);
        kD(0);
        kG(0);
        gravityArmPositionOffset(0.25);
        addConfig();
    }

    // private Command goToSetpoint(Setpoint setpoint) {
    //     return run(co -> {
    //         this.setPV(setpoint.angle.in(Rotations));
    //         co.park();
    //     }).named("CLIMBER GO TO" + setpoint);
    // }

    @Override
    public void log() {
        table.log("position", this.getAngle());
        table.log("voltage", this.getMotorVoltageMeasure());
    }
}
