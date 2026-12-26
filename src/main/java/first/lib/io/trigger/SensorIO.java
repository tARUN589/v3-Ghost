package first.lib.io.trigger;

import static org.wpilib.units.Units.Seconds;

import org.wpilib.telemetry.TelemetryLoggable;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.units.measure.Time;
import first.robot.Robot;

public abstract class SensorIO implements TelemetryLoggable {

	private final Time debounceTime;
	private final Debouncer debouncer;
	protected final String name;

	public SensorIO(Time debounceTime, String name) {
		this.debounceTime = debounceTime;
		debouncer = new Debouncer(debounceTime.in(Seconds));
		this.name = name;
	}

	public abstract boolean get();

	public void update() {}

	public boolean getDebounced() {
		return debouncer.calculate(get());
	}

	public boolean getDebouncedIfReal() {
		return Robot.isReal() ? getDebounced() : true;
	}

	@Override
	public void logTo(TelemetryTable table) {
		table.log(name + "/Input", get());
		table.log(name + "/Input", getDebounced());
	}
}