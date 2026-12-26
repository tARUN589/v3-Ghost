package first.lib.io;

import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.telemetry.TelemetryLoggable;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.Units;
import org.wpilib.units.measure.Time;

import static org.wpilib.units.Units.Seconds;

import org.wpilib.command3.Command;

import first.robot.Robot;

public abstract class BeamBreakIO implements TelemetryLoggable {
	private final Debouncer debouncer;
	private final String name;

	public BeamBreakIO(Time debounce, String name) {
		debouncer = new Debouncer(debounce.in(Units.Seconds), DebounceType.BOTH);
		this.name = name;
	}

	public abstract boolean get();

	public boolean getInverted() {
		return !get();
	}

	public boolean getDebounced() {
		return debouncer.calculate(get());
	}

	public boolean getDebouncedIfReal() {
		return Robot.isReal() && getDebounced();
	}

	public Command stateWait(boolean state) {
		return Command.noRequirements(coroutine -> {
			while(get() != state) {
				coroutine.yield();
			}
		}).named("State Wait");
	}

	public Command stateWaitWithDebounce(boolean state) {
		return Command.noRequirements(coroutine -> {
			while(getDebounced() != state) {
				coroutine.yield();
			}
		}).named("State Wait With Debounce");
	}

	public Command stateWaitIfReal(boolean state, double waitSecondsSim) {
		Time duration = Seconds.of(waitSecondsSim);

		if (Robot.isReal()) {
			return stateWait(state);
		} else {
			return Command.noRequirements(coroutine -> {coroutine.wait(duration);}).named("Wait Seconds Sim");
		}
	}

	public Command stateWaitWithDebounceIfReal(boolean state, double waitSecondsSim) {
		Time duration = Seconds.of(waitSecondsSim);

		if (Robot.isReal()) {
			return stateWaitWithDebounce(state);
		} else {
			return Command.noRequirements(coroutine -> {coroutine.wait(duration);}).named("Wait Seconds Sim");
		}
	}

	@Override
	public void logTo(TelemetryTable table) {
    	// Shared beam-break telemetry
	}
}