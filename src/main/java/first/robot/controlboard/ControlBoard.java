package first.robot.controlboard;

import org.wpilib.command3.Command;

import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.elevator.Elevator;
import first.robot.subsystems.end_effector.EndEffector;
import first.robot.subsystems.superstructure.Superstructure;
import first.robot.subsystems.superstructure.SuperstructureConstants;
import first.robot.subsystems.wrist.Wrist;

public class ControlBoard {
    private Drive drive;
	private EndEffector endEffector;
    private Wrist wrist;
    private Elevator elevator;
	private Superstructure superstructure;

    public ControlBoard(Drive drive, EndEffector endEffector, Wrist wrist, Elevator elevator, Superstructure superstructure) {
        this.drive = drive;
		this.endEffector = endEffector;
        this.wrist = wrist;
        this.elevator = elevator;
        this.superstructure = superstructure;
    }

    public void configureBindings() {
        //Driver Auto Score

        //Driver Binds
        ControlBoardConstants.mDriverController.leftTrigger().onTrue(superstructure.intakeCoral());
        ControlBoardConstants.mDriverController.rightTrigger().onTrue(superstructure.score());

        ControlBoardConstants.mDriverController.a().onTrue(superstructure.stage());
        ControlBoardConstants.mDriverController.b().onTrue(superstructure.elevatorL2());
        ControlBoardConstants.mDriverController.x().onTrue(superstructure.elevatorL3());
        ControlBoardConstants.mDriverController.y().onTrue(superstructure.elevatorL4());

        //Operator Manual Binds
        ControlBoardConstants.mOperatorController.dpadUp().onTrue(wrist.setpointCommand(wrist.SCORE));
        ControlBoardConstants.mOperatorController.dpadDown().onTrue(wrist.setpointCommand(wrist.STAGE));

        ControlBoardConstants.mOperatorController.dpadLeft().whileTrue(endEffector.followSetpointCommand(() -> endEffector.INTAKE));
        ControlBoardConstants.mOperatorController.dpadRight().whileTrue(endEffector.followSetpointCommand(() -> endEffector.SCORE));

        ControlBoardConstants.mOperatorController.a().onTrue(elevator.setpointCommand(elevator.STAGE));
        ControlBoardConstants.mOperatorController.b().onTrue(elevator.setpointCommand(elevator.L2));
        ControlBoardConstants.mOperatorController.x().onTrue(elevator.setpointCommand(elevator.L3));
        ControlBoardConstants.mOperatorController.y().onTrue(elevator.setpointCommand(elevator.L4));

        //Toggles
        ControlBoardConstants.mOperatorController.leftTrigger().onTrue(Command.noRequirements(coroutine -> {SuperstructureConstants.canRangeManual.set(!SuperstructureConstants.canRangeManual.get());}).named("Manual CANRange Toggle"));
        ControlBoardConstants.mOperatorController.leftStick().onTrue(Command.noRequirements(coroutine -> {SuperstructureConstants.canRangeIgnore.set(!SuperstructureConstants.canRangeIgnore.get());}).named("CANRange Ignore Toggle"));
    }
}
