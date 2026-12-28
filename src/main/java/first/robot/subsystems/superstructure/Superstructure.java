package first.robot.subsystems.superstructure;

import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Seconds;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.system.Timer;

import first.lib.commands.PIDToPoseCommand;
import first.lib.io.MotorIO.Setpoint;
import first.lib.util.FieldLayout;
import first.lib.util.FieldLayout.Branch;
import first.robot.Constants;
import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.elevator.Elevator;
import first.robot.subsystems.elevator.ElevatorConstants;
import first.robot.subsystems.end_effector.EndEffector;
import first.robot.subsystems.vision.Vision;
import first.robot.subsystems.wrist.Wrist;

public class Superstructure implements Mechanism {
    private final Drive drive;
    private final EndEffector endEffector;
    private final Wrist wrist;
    private final Elevator elevator;
    private final Vision vision;

    private boolean isPathFollowing = false;
    public double maintainHeadingEpsilon = 0.25;

    private State state = State.IDLE;

    private enum State {
        IDLE,
        INTAKING,
        ELEVATOR,
        SCORING
    }

    public Superstructure(Drive drive, EndEffector endEffector, Wrist wrist, Elevator elevator, Vision vision) {
        this.drive = drive;
        this.endEffector = endEffector;
        this.wrist = wrist;
        this.elevator = elevator;
        this.vision = vision;
    }

    public void periodic() {
        Logger.recordOutput("End Effector Roller Speed", endEffector.getVelocity().in(RPM), RPM);
        Logger.recordOutput("Wrist Position", wrist.getPosition().in(Degrees), Degrees);
        Logger.recordOutput("Elevator Position", ElevatorConstants.converter.toDistance(elevator.getPosition()).in(Meters), Meters);
        Logger.recordOutput("Elevator Position Rot", elevator.getPosition().in(Rotations), Rotations);
        Logger.recordOutput("Elevator Velocity Rot", elevator.getVelocity().in(RotationsPerSecond), RotationsPerSecond);
        Logger.recordOutput("Coral Staged?", coralStaged());
        Logger.recordOutput("Tunables/Max Roller Time", SuperstructureConstants.maxRollerTime.get());
        Logger.recordOutput("Tunables/CANRange Ignore", SuperstructureConstants.canRangeIgnore.get());
        Logger.recordOutput("Tunables/CANRange Manual", SuperstructureConstants.canRangeManual.get());
        Logger.recordOutput("Tunables/ThriftyCam Ignore", vision.thriftyIgnore.get());
        Logger.recordOutput("Robot State", state);
        Logger.recordOutput("Robot Aligning", isPathFollowing);
        Logger.recordOutput("Driver Station/Is Red Alliance", Constants.isRedAlliance);

        SuperstructureConstants.CANRanges.update();
    }

    public void setSuperStructureDefault() {
        endEffector.setDefaultCommand(endEffector.setpointCommand(endEffector.IDLE));
    }

    //Staging Booleans
    public boolean coralStaged() {
        if (SuperstructureConstants.canRangeIgnore.get()) {
            return SuperstructureConstants.canRangeManual.get();
        } else {
            return SuperstructureConstants.CANRanges.Arm.CAN.getDebounced();
        }
    }

    //Superstructure Commands
    public Command stage() {
        return run(coroutine -> {
            state = State.ELEVATOR;
            coroutine.await(Command.parallel(
                elevator.setpointCommandWithWait(elevator.STAGE),
                wrist.setpointCommandWithWait(wrist.STAGE)
            ).named("Stage Parallel"));
            state = State.IDLE;
        }).named("Stage");
    }

    public Command intakeCoral() {
        return run(coroutine -> {
            if(!coralStaged()) {
                coroutine.await(stage());

                double startTime = Timer.getTimestamp();
                state = State.INTAKING;
                coroutine.fork(endEffector.followSetpointCommand(() -> endEffector.INTAKE).withTimeout(Seconds.of(SuperstructureConstants.maxRollerTime.get())));
                while(!coralStaged() && Timer.getTimestamp() - startTime < SuperstructureConstants.maxRollerTime.get()) {
                    coroutine.yield();
                }
                state = State.IDLE;
            }
        }).named("Intake Coral");
    }

    public Command elevatorL2() {
        return run(coroutine -> {
            if(!coralStaged()) {
                coroutine.await(intakeCoral());
            }

            state = State.ELEVATOR;
            coroutine.await(Command.parallel(
                elevator.setpointCommandWithWait(elevator.L2),
                wrist.setpointCommandWithWait(wrist.SCORE)
            ).named("L2 Parallel"));
            state = State.IDLE;
        }).named("Elevator L2");
    }

    public Command elevatorL3() {
        return run(coroutine -> {
            if(!coralStaged()) {
                coroutine.await(intakeCoral());
            }

            state = State.ELEVATOR;
            coroutine.await(Command.parallel(
                elevator.setpointCommandWithWait(elevator.L3),
                wrist.setpointCommandWithWait(wrist.SCORE)
            ).named("L3 Parallel"));
            state = State.IDLE;
        }).named("Elevator L4");
    }

    public Command elevatorL4() {
        return run(coroutine -> {
            if(!coralStaged()) {
                coroutine.await(intakeCoral());
            }

            state = State.ELEVATOR;
            coroutine.await(Command.parallel(
                elevator.setpointCommandWithWait(elevator.L4),
                wrist.setpointCommandWithWait(wrist.SCORE)
            ).named("L4 Parallel"));
            state = State.IDLE;
        }).named("Elevator L4");
    }

    public Command score() {
        return run(coroutine -> {
            Setpoint initialStage = elevator.getSetpoint();
            if(!coralStaged()) {
                coroutine.await(intakeCoral());

                if (initialStage.equals(elevator.STAGE)) {
                    return;
                }

                state = State.ELEVATOR;
                coroutine.await(Command.parallel(
                    elevator.setpointCommandWithWait(initialStage),
                    wrist.setpointCommandWithWait(wrist.SCORE)
                ).named("Reset Elevator"));
            }
            
            state = State.SCORING;
            coroutine.await(wrist.setpointCommandWithWait(wrist.SCORE));

            double startTime = Timer.getTimestamp();
            coroutine.fork(endEffector.followSetpointCommand(() -> endEffector.SCORE).withTimeout(Seconds.of(SuperstructureConstants.maxRollerTime.get())));
            while(coralStaged() && Timer.getTimestamp() - startTime < SuperstructureConstants.maxRollerTime.get()) {
                coroutine.yield();
            }

            state = State.ELEVATOR;
            if(!coralStaged()) {
                coroutine.await(stage());
            }
            state = State.IDLE;
        }).named("Score");
    }

    //Auto Align
    public void setPathFollowing(boolean isFollowing) {
		  isPathFollowing = isFollowing;
	}

    public boolean isRightSide() {
        boolean greaterY = drive.getPose().getY() > FieldLayout.kFieldWidth.div(2.0).in(Meters);

        if (Constants.isRedAlliance) {
            return greaterY;
        } else {
            return !greaterY;
        }
    }

    public Pose2d getCoralPose(boolean isLeft) {
        return FieldLayout.handleAllianceFlip(FieldLayout.getCoralScoringPose(Branch.getClosestLeftRightBranch(isLeft, drive.getPose(), Constants.isRedAlliance)), Constants.isRedAlliance);
    }

    public Command leftAlign() {
        return run(coroutine -> {
            coroutine.await(new PIDToPoseCommand(drive, this, getCoralPose(true), SuperstructureConstants.reefAlignError, SuperstructureConstants.reefAlignAngleError));
        }).named("Left Branch Align");
    }

    public Command rightAlign() {
        return run(coroutine -> {
            coroutine.await(new PIDToPoseCommand(drive, this, getCoralPose(false), SuperstructureConstants.reefAlignError, SuperstructureConstants.reefAlignAngleError));
        }).named("Right Branch Align");
    }

    public Command stationAlign() {
        return run (coroutine -> {
            if (isRightSide()) {
                coroutine.await(new PIDToPoseCommand(drive, this, FieldLayout.handleAllianceFlip(FieldLayout.blueRightStationAlignPose, Constants.isRedAlliance), SuperstructureConstants.stationAlignError, SuperstructureConstants.stationAlignAngleError));
            } else {
                coroutine.await(new PIDToPoseCommand(drive, this, FieldLayout.handleAllianceFlip(FieldLayout.mirrorAboutY(FieldLayout.blueRightStationAlignPose, FieldLayout.kFieldWidth.div(2.0)), Constants.isRedAlliance), SuperstructureConstants.stationAlignError, SuperstructureConstants.stationAlignAngleError));
            }
        }).named("Station Align");
    }

    public Command leftAlignSmart() {
        return run(coroutine -> {
            if (coralStaged()) {
                coroutine.await(leftAlign());
            } else {
                coroutine.await(stationAlign());
            }
        }).named("Smart Left Branch Align");
    }

    public Command rightAlignSmart() {
        return run(coroutine -> {
            if (coralStaged()) {
                coroutine.await(rightAlign());
            } else {
                coroutine.await(stationAlign());
            }
        }).named("Smart Right Branch Align");
    }
}
