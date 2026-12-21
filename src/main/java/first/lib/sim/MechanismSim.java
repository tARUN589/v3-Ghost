package first.lib.sim;

import org.wpilib.units.Measure;
import org.wpilib.units.Unit;
import org.wpilib.units.Units;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Voltage;
import org.wpilib.system.Timer;

/**
 * Abstract class for simulatable mechanisms.
 */
public abstract class MechanismSim {
	private Time lastTimeStamp;
	private final double gearing;

	/**
	 * Converts mechanism units to rotor units by accounting for gearing.
	 *
	 * @param mechansim Mechanism units.
	 * @return Rotor units.
	 */
	public <U extends Unit> Measure<U> mechanismToRotor(Measure<U> mechanism) {
		return mechanism.times(gearing);
	}

	/**
	 * Sets the motor voltage of the simulated mechanism.
	 *
	 * @param voltage Voltage to set.
	 */
	public abstract void setVoltage(Voltage voltage);

	/**
	 * Gets the mechansim position of the simulated system.
	 *
	 * @return Position of mechanism.
	 */
	public abstract Angle getPosition();

	/**
	 * Gets the mechansim velcocity of the simulated system.
	 *
	 * @return Velocity of mechanism.
	 */
	public abstract AngularVelocity getVelocity();

	/**
	 * Gets the stator current of the simulated system.
	 *
	 * @return Stator Current.
	 */
	public abstract Current getStatorCurrent();

	/**
	 * Updates the simulation based off the time since the last update.
	 *
	 * @param deltaTime The time since last update.
	 */
	protected abstract void update(Time deltaTime);

	/**
	 * Sets the simulation to be in a certain state.
	 *
	 * @param angle Angle to set.
	 * @param velocity Velocity to set.
	 */
	public abstract void setState(Angle angle, AngularVelocity velocity);

	/**
	 * Simulates the mechansim based on the change in time since the last time it was simulated.
	 */
	public void simulate() {
		Time currentTimestamp = Units.Seconds.of(Timer.getTimestamp());
		update(currentTimestamp.minus(lastTimeStamp));
		lastTimeStamp = currentTimestamp;
	}

	/***
	 * Creates a MechanismSim
	 */
	protected MechanismSim(double gearing) {
		lastTimeStamp = Units.Seconds.of(Timer.getTimestamp());
		this.gearing = gearing;
	}
}