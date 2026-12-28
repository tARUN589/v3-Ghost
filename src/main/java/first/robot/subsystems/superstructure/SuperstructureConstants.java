package first.robot.subsystems.superstructure;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Seconds;

import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Time;

import com.ctre.phoenix6.configs.CANrangeConfiguration;
import com.ctre.phoenix6.configs.FovParamsConfigs;
import com.ctre.phoenix6.configs.ProximityParamsConfigs;
import com.ctre.phoenix6.configs.ToFParamsConfigs;
import com.ctre.phoenix6.signals.UpdateModeValue;

import first.lib.io.trigger.CANRangeSensorIO;
import first.lib.io.trigger.CANRangeSensorIO.CANRangeTriggerIOConfig;
import first.lib.io.trigger.SensorIO;
import first.lib.io.trigger.SimulatedSensorIO;
import first.robot.Ports;
import first.robot.Robot;

public class SuperstructureConstants {
	public static final TunableBoolean canRangeIgnore = Tunables.addBoolean("CANRange Ignore", false);
    public static final TunableBoolean canRangeManual = Tunables.addBoolean("CANRange Manual", false);
    public static final TunableDouble maxRollerTime = Tunables.addDouble("Max Roller Time", 2.0);

	public static final Distance reefAlignError = Inches.of(4.0);
	public static final Angle reefAlignAngleError = Degrees.of(7.5);
	public static final Distance stationAlignError = Inches.of(8.0);
	public static final Angle stationAlignAngleError = Degrees.of(15.0);

	public static Distance getAutoAlignScoringDistanceEpsilon() {
		return Inches.of(0);
	}
	
	public static Angle getAutoAlignScoringAngleEpsilon() {
		return Degrees.of(0);
	}

	public static Time getAutoAlignScoringDelay() {
		return Seconds.of(0);
	}

    class CANRanges {
		private static final double MIN_SIGNAL_THRESHOLD = 2500;

		public static final CANrangeConfiguration createBaseConfig() {
			return new CANrangeConfiguration()
					.withProximityParams(new ProximityParamsConfigs()
							.withMinSignalStrengthForValidMeasurement(MIN_SIGNAL_THRESHOLD)
							.withProximityHysteresis(0.01)
							.withProximityThreshold(0.57))
					.withToFParams(new ToFParamsConfigs()
							.withUpdateFrequency(30)
							.withUpdateMode(UpdateModeValue.ShortRangeUserFreq));
		}

		class Arm {
			private static final Distance MAX_DISTANCE = Meters.of(0.2);
			private static final Time DEBOUNCE_TIME = Seconds.of(0.75);

			private static CANrangeConfiguration getConfig() {
				return createBaseConfig()
						.withFovParams(new FovParamsConfigs()
								.withFOVCenterX(Degrees.of(0))
								.withFOVCenterY(Degrees.of(0))
								.withFOVRangeX(Degrees.of(27))
								.withFOVRangeY(Degrees.of(6.75)));
			}

			private static final CANRangeTriggerIOConfig CONFIG = new CANRangeSensorIO.CANRangeTriggerIOConfig(
					Ports.CANRANGE.id,
					Ports.CANRANGE.bus,
					5,
					getConfig(),
					MIN_SIGNAL_THRESHOLD,
					MAX_DISTANCE,
					"Hopper CAN");

			public static final SensorIO getCANRange() {
				if (Robot.isReal()) {
					try {
						return new CANRangeSensorIO(CONFIG, DEBOUNCE_TIME);
					} catch (Exception e) {
						return new SimulatedSensorIO(() -> false, DEBOUNCE_TIME);
					}
				} else {
					return new SimulatedSensorIO(() -> false, DEBOUNCE_TIME);
				}
			}

			public static final SensorIO CAN = getCANRange();
		}

		public static void update() {
			SuperstructureConstants.CANRanges.Arm.CAN.update();
		}
	}
}
