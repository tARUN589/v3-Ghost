package first.robot.controlboard;

import org.wpilib.command3.button.CommandXboxController;

public class ControlBoardConstants {
    public static final CommandXboxController mDriverController = new CommandXboxController(0);
	public static final CommandXboxController mOperatorController = new CommandXboxController(1);
    
    public static final double stickDeadband = 0.05;
}
