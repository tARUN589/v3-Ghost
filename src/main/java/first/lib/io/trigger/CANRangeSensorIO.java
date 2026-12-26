package first.lib.io.trigger;

import static org.wpilib.units.Units.Meters;

import org.wpilib.telemetry.TelemetryTable;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.CANrangeConfiguration;
import com.ctre.phoenix6.hardware.CANrange;
import org.wpilib.units.Units;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Time;
import first.lib.logging.LogUtil;

public class CANRangeSensorIO extends SensorIO {

	protected final CANrange range;
	protected final CANRangeTriggerIOConfig config;

	private final CANRangeTriggerIOInputs inputs = new CANRangeTriggerIOInputs();

	public CANRangeSensorIO(CANRangeTriggerIOConfig config, Time debounceTime) {
		super(debounceTime, config.name);
		this.config = config;
		range = new CANrange(config.portID(), config.bus());
		StatusCode endResultCode = StatusCode.TxTimeout;
		for (int i = 0; i < config.numMaxAppliedConfig; i++) {
			if ((endResultCode = range.getConfigurator().apply(config.deviceConfig)).isOK()) {
				break;
			}
		}
		if (endResultCode.isError()) {
			LogUtil.timestampError("UNABLE TO CREATE CANRANGE " + config.name);
			throw new RuntimeException("Failed to create object");
		}
	}

	@Override
	public void update() {
		super.update();
		inputs.signalStrength = range.getSignalStrength().getValueAsDouble();
		inputs.distance = range.getDistance().getValue();
	}

	@Override
	public boolean get() {
		return inputs.signalStrength >= (config.minSignalStrengthThreshold)
				&& inputs.distance.lte(config.maxDistanceThreshold);
	}

	@Override
	public void logTo(TelemetryTable table) {
		table.log(name + "/HeartBeat", range.isConnected());
		table.log(name + "/Distance", inputs.distance.in(Meters));
		table.log(name + "/Signal Strength", inputs.signalStrength);
	}

	public record CANRangeTriggerIOConfig(
			int portID,
			CANBus bus,
			int numMaxAppliedConfig,
			CANrangeConfiguration deviceConfig,
			double minSignalStrengthThreshold,
			Distance maxDistanceThreshold,
			String name) {}

	private class CANRangeTriggerIOInputs {
		private double signalStrength = 0.0;
		private Distance distance = Units.Meters.of(0.0);
	}
}