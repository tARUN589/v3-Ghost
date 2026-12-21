package first;

import first.robot.Robot;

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
}
