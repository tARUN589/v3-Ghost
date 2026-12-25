package first.lib.bases;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

import first.lib.io.MotorIO;
import first.lib.io.MotorIO.Setpoint;
import first.lib.logging.LoggedTracer;

import java.util.function.Supplier;

/**
 * Base subsystem for any subsystem that uses motors.
 */
public class MotorSubsystem<IO extends MotorIO> implements Mechanism {
	protected final IO io;
	protected final String name;

	/**
	 * Creates a MotorSubsystem with a MotorIO and name for telemetry.
	 * @param io MotorIO for the subsystem.
	 * @param name Name for telemetry.
	 */
	public MotorSubsystem(IO io, String name) {
		this.io = io;
		this.name = name;

		Scheduler.getDefault().addPeriodic(this::periodic);
	}

	public void periodic() {
		io.updateAndLogInputs(name + " Inputs");
		// Robot.batteryLogger.reportCurrentUsage(name, getSupplyCurrent().in(Units.Amps));
		outputTelemetry();
	}

	/**
	 * Outputs subsystem readings and to SmartDashboard.
	 */
	public void outputTelemetry() {
		LoggedTracer.record(name);
	}

	/**
	 * Gets the last read position of the subsystem's main motor.
	 *
	 * @return Position of the subsystem.
	 */
	public Angle getPosition() {
		return io.getPosition();
	}

	/**
	 * Gets the last read velocity of the subsystem's main motor.
	 *
	 * @return Velocity of the subsystem.
	 */
	public AngularVelocity getVelocity() {
		return io.getVelocity();
	}

	/**
	 * Gets the last read stator current of the subsystem's main motor.
	 *
	 * @return Stator current of the subsystem.
	 */
	public Current getStatorCurrent() {
		return io.getStatorCurrent();
	}

	/**
	 * Gets the last read supply current of the subsystem's main motor.
	 *
	 * @return Supply current of the subsystem.
	 */
	public Current getSupplyCurrent() {
		return io.getSupplyCurrent();
	}

	/**
	 * Gets the last read output voltage of the subsystem's main motor.
	 *
	 * @return Output voltage of the subsystem.
	 */
	public Voltage getMotorVoltage() {
		return io.getMotorVoltage();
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
	 * Gets the last applied setpoint to the MotorIO.
	 *
	 * @return Last applied Setpoint.
	 */
	public Setpoint getSetpoint() {
		return io.getSetpoint();
	}

	/**
	 * Applies a Setpoint to the MotorIO.
	 *
	 * @param setpoint Setpoint to apply.
	 */
	public void applySetpoint(Setpoint setpoint) {
		io.applySetpoint(setpoint);
	}

	/**
	 * Creates a one time, instantaneus command for the subsystem to go to a given Setpoint.
	 *
	 * @param setpoint Setpoint to go to.
	 * @return One time Command for the subsystem.
	 */
	public Command setpointCommand(Setpoint setpoint) {
		return run(couroutine -> {
			applySetpoint(setpoint);
		}).named("SetpointCommand");
	}

	/**
	 * Creates a continous command for the subsystem to repeatedly go to a supplied setpoint.
	 *
	 * @param setpoint Supplier of setpoint to go to.
	 * @return Continuous Command for the subsystem.
	 */
	public Command followSetpointCommand(Supplier<Setpoint> supplier) {
		return run(couroutine -> {
			while (true) {
				applySetpoint(supplier.get());
				couroutine.yield();
			}
		}).named("FollowSetpointCommand");
	}

	/**
	 * Disabled this Subsystem's MotorIO. Setpoints can still be set when disabled but will not be applied until re-enabled.
	 */
	public void disable() {
		io.disable();
	}

	/**
	 * Enables this Subsystem's MotorIO. Immediatly applies the last set setpoint including setpoints set when disabled. MotorIO is enabled by default.
	 */
	public void enable() {
		io.enable();
	}

	/**
	 * Creates a command to disable this Subsystem's MotorIO.
	 *
	 * @return An instantaneus Command not requiring this Subsystem.
	 */
	public Command disableCommand() {
		return run(couroutine -> {
			io.disable();
		}).named("DisableCommand");
	}

	/**
	 * Creates a command to enable this Subsystem's MotorIO.
	 *
	 * @return An instantaneus Command not requiring this Subsystem.
	 */
	public Command enableCommand() {
		return run(couroutine -> {
			io.enable();
		}).named("EnableCommand");
	}
}