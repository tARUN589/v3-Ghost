package first.robot.controlboard;

import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.end_effector.EndEffector;
import first.robot.subsystems.superstructure.Superstructure;
import first.robot.subsystems.wrist.Wrist;

public class ControlBoard {
    private Drive drive;
	private EndEffector endEffector;
    private Wrist wrist;
	private Superstructure superstructure;

    public ControlBoard(Drive drive, EndEffector endEffector, Wrist wrist, Superstructure superstructure) {
        this.drive = drive;
		this.endEffector = endEffector;
        this.wrist = wrist;
        this.superstructure = superstructure;
    }

    public void configureBindings() {
        //Manual Binds
        ControlBoardConstants.mOperatorController.dpadUp().onTrue(wrist.setpointCommand(Wrist.SCORE));
        ControlBoardConstants.mOperatorController.dpadDown().onTrue(wrist.setpointCommand(Wrist.STAGE));
    }
}
