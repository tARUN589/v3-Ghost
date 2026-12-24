package first.lib.bases;

import org.wpilib.units.BaseUnits;
import org.wpilib.units.Units;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Voltage;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.system.Timer;
import org.wpilib.command3.Command;

import first.lib.io.MotorIO;
import first.lib.io.MotorIO.Setpoint;
import first.lib.util.DelayedBoolean;
import first.lib.util.Util;

/**
 * Base subsystem for any subsystem that uses motors and requires precise position control.
 */
public class ServoMotorSubsystem<IO extends MotorIO> extends MotorSubsystem<IO> {
	protected final Angle epsilonThreshold;

	// Homing-specific variables
	protected boolean isHomingSubsystem;
	private ServoHomingConfig homingConfig;
	private boolean mHoming = false;
	private boolean mNeedsToHome = true;
	private DelayedBoolean mHomingDelay;

	private final Debouncer debouncer = new Debouncer(0.25);

	/**
	 * Creates a *non-homing* ServoMotorSubsystem with a MotorIO, name for telemetry, and threshold for differences in measurement.
	 *
	 * @param io MotorIO for the subsystem.
	 * @param name Name for telemetry.
	 * @param epsilonThreshold Acceptable error range for position.
	 */
	public ServoMotorSubsystem(IO io, String name, Angle epsilonThreshold) {
		super(io, name);
		this.isHomingSubsystem = false;
		this.epsilonThreshold = epsilonThreshold;
	}

	/**
	 * Creates a *homing* ServoMotorSubsystem with a MotorIO, name for telemetry, and threshold for differences in measurement.
	 *
	 * @param io MotorIO for the subsystem.
	 * @param name Name for telemetry.
	 * @param epsilonThreshold Acceptable error range for position.
	 * @param config Homing configuration.
	 */
	public ServoMotorSubsystem(IO io, String name, Angle epsilonThreshold, ServoHomingConfig config) {
		this(io, name, epsilonThreshold);
		this.isHomingSubsystem = true;
		homingConfig = config;
		mHomingDelay = new DelayedBoolean(Timer.getTimestamp(), homingConfig.kHomingTimeout.in(Units.Seconds));
	}

	@Override
	public void periodic() {
		super.periodic();
	}

	/**
	 * Determines whether the currently set setpoint is near subsystem's home position.
	 *
	 * @return True if setpoint is near the home position, false if not.
	 */
	public boolean setpointNearHome() {
		return getSetpoint().mode.isPositionControl()
				&& Util.epsilonEquals(
						getSetpointDoubleInUnits(),
						homingConfig.kHomePosition.in(io.unitType),
						epsilonThreshold.in(io.unitType));
	}

	/**
	 * Determines whether the subsystem is near it's homing position.
	 *
	 * @return True if currently near home position, false if not.
	 */
	public boolean nearHomingLocation() {
		return nearPosition(homingConfig.kHomePosition);
	}

	/**
	 * Determines whether the subsystem is near it's position setpoint.
	 *
	 * @return True if currently near setpoint, false if not. Returns false if not in position control.
	 */
	public boolean nearPositionSetpoint() {
		return (getSetpoint().mode.isPositionControl()) && nearPosition(getPosition());
	}

	/**
	 * Gets the current setpoint value of the MotorIO using units of the MotorIO.
	 *
	 * @return Setpoint in mechanism units.
	 */
	public double getSetpointDoubleInUnits() {
		return io.getSetpointDoubleInUnits();
	}

	/**
	 * Determines whether the subsystem is near a given position.
	 *
	 * @param mechanismPosition Position to compare to.
	 * @return True if near provided position, false if not.
	 */
	public boolean nearPosition(Angle mechanismPosition) {
		return Util.epsilonEquals(
				getPosition().in(BaseUnits.AngleUnit),
				mechanismPosition.in(BaseUnits.AngleUnit),
				epsilonThreshold.in(BaseUnits.AngleUnit));
	}

	@Override
	public void applySetpoint(Setpoint setpoint) {
		super.applySetpoint(setpoint);
		if (isHomingSubsystem) {
			if (mHoming) {
				mHoming = false;
				useSoftLimits(true);
			}
			if (!setpointNearHome()) {
				mNeedsToHome = true;
			}
		}
	}

	/**
	 * Creates a Command that waits until the mechanism is near a given position.
	 *
	 * @param mechanismPosition Position to evaluate proximity to.
	 * @return A wait command.
	 */
	public Command waitForPositionCommand(Angle mechanismPosition) {
		return Command.waitUntil(() -> {
			return nearPosition(mechanismPosition);
		}).named("Wait For Position");
	}

	/**
	 * Creates a Command that goes to a setpoint and then waits until the mechanism is the setpoint's position.
	 *
	 * @param mechanismPosition Position to evaluate proximity to.
	 * @return A new Command to apply setpoint and wait.
	 */
	public Command setpointCommandWithWait(Setpoint setpoint) {
		return run(coroutine -> {
			coroutine.fork(waitForPositionCommand(BaseUnits.AngleUnit.of(setpoint.baseUnits)));

			coroutine.await(setpointCommand(setpoint));
		}).named("Setpoint Command With Wait");
	}

	/**
	 * Creates a Command that goes to a setpoint and waits until either:
	 * 1) the mechanism is near the setpoint's position, or
	 * 2) stator current rises above a provided threshold.
	 *
	 * @param setpoint Setpoint to apply.
	 * @param statorCurrentThreshold Stator current threshold that ends the wait when exceeded.
	 * @return A new Command to apply setpoint and wait with current escape condition.
	 */
	public Command setpointCommandWithWait(Setpoint setpoint, Current statorCurrentThreshold) {
		return run(coroutine -> {
			coroutine.fork(Command.waitUntil(() ->
					nearPosition(BaseUnits.AngleUnit.of(setpoint.baseUnits))
					|| debouncer.calculate(getStatorCurrent().gte(statorCurrentThreshold))
				).named("Wait Until Angle/Current Threshold"));

			coroutine.await(setpointCommand(setpoint));
		}).named("Setpoint Command With Wait");
	}

	/**
	 * Enables or disables soft limits.
	 *
	 * @param enable True to enable, soft to disable.
	 */
	public void useSoftLimits(boolean enable) {
		io.useSoftLimits(enable);
	}

	/**
	 * Sets neutral mode to brake or coast.
	 *
	 * @param wantsBrake True for brake, false for coast.
	 */
	public void setNeutralBrake(boolean wantsBrake) {
		io.setNeutralBrake(wantsBrake);
	}

	/**
	 * Set's the mechanism's current location as a given position.
	 *
	 * @param mechanismPosition the mechanism's position to set location as.
	 */
	public void setCurrentPosition(Angle position) {
		io.setCurrentPosition(position);
	}

	/**
	 * Configuration to make a homing ServoMotorSubsystem
	 */
	public static class ServoHomingConfig {
		public Angle kHomePosition;
		public Voltage kHomingVoltage;
		public Time kHomingTimeout;
		public AngularVelocity kSetHomedVelocity;
	}
}
