package first.robot;

import org.wpilib.hardware.bus.CANPort;

import com.ctre.phoenix6.CANBus;

import choreo.auto.AutoFactory;

public class Constants {
    private static boolean simExtensionSelected() {
    	String ext = System.getenv("HALSIM_EXTENSIONS");
    	return ext != null && !ext.isBlank();
	}
    
    public static final Mode mode = Robot.isReal() ? Mode.REAL : simExtensionSelected() ? Mode.SIM : Mode.REPLAY;
    
    public static enum Mode {
        REAL,
        SIM,
        REPLAY
    }

    public static final CANBus can0 = new CANBus(CANPort.CAN_S0);
    public static final CANBus can1 = new CANBus(CANPort.CAN_S1);
    public static final CANBus can2 = new CANBus(CANPort.CAN_S2);
    public static final CANBus can3 = new CANBus(CANPort.CAN_S3);
    public static final CANBus can4 = new CANBus(CANPort.CAN_S4);

	public static boolean isRedAlliance;
	public static CANBus climbBus = can0;
    public static CANBus superstructureBus = can3;

     static {
		Constants.isRedAlliance = false;
	}
}
