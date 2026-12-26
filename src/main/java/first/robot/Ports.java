package first.robot;

import com.ctre.phoenix6.CANBus;

/**
 * Holds ports IDs and canbuses for superstructure (subsystems that are not drivetrain)
 * dont use ports 0-7, those are for drivebase motors
 */
public enum Ports {
	ELEVATOR(8, Constants.superstructureBus),
	ELEVATOR_FOLLOWER(9, Constants.superstructureBus),
	WRIST(10, Constants.superstructureBus),
	END_EFFECTOR(11, Constants.superstructureBus),
	END_EFFECTOR_FOLLOWER(12, Constants.superstructureBus),
	CLIMB(13, Constants.climbBus),

	CANRANGE(0, Constants.superstructureBus);

	public final int id;
	public final CANBus bus;

	private Ports(int id, CANBus bus) {
		this.id = id;
		this.bus = bus;
	}
}