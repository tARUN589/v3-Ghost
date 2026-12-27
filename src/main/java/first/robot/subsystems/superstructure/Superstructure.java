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
import org.wpilib.system.Timer;

import first.lib.io.MotorIO.Setpoint;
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
            coroutine.await(Command.parallel(
                elevator.setpointCommandWithWait(elevator.STAGE),
                wrist.setpointCommandWithWait(wrist.STAGE)
            ).named("Stage Parallel"));
        }).named("Stage");
    }

    public Command intakeCoral() {
        return run(coroutine -> {
            if(!coralStaged()) {
                coroutine.await(stage());

                double startTime = Timer.getTimestamp();
                coroutine.fork(endEffector.followSetpointCommand(() -> endEffector.INTAKE).withTimeout(Seconds.of(SuperstructureConstants.maxRollerTime.get())));
                while(!coralStaged() && Timer.getTimestamp() - startTime < SuperstructureConstants.maxRollerTime.get()) {
                    coroutine.yield();
                }
            }
        }).named("Intake Coral");
    }

    public Command elevatorL2() {
        return run(coroutine -> {
            if(!coralStaged()) {
                coroutine.await(intakeCoral());
            }

            coroutine.await(Command.parallel(
                elevator.setpointCommandWithWait(elevator.L2),
                wrist.setpointCommandWithWait(wrist.SCORE)
            ).named("L2 Parallel"));
        }).named("Elevator L2");
    }

    public Command elevatorL3() {
        return run(coroutine -> {
            if(!coralStaged()) {
                coroutine.await(intakeCoral());
            }

            coroutine.await(Command.parallel(
                elevator.setpointCommandWithWait(elevator.L3),
                wrist.setpointCommandWithWait(wrist.SCORE)
            ).named("L3 Parallel"));
        }).named("Elevator L4");
    }

    public Command elevatorL4() {
        return run(coroutine -> {
            if(!coralStaged()) {
                coroutine.await(intakeCoral());
            }

            coroutine.await(Command.parallel(
                elevator.setpointCommandWithWait(elevator.L4),
                wrist.setpointCommandWithWait(wrist.SCORE)
            ).named("L4 Parallel"));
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

                coroutine.await(Command.parallel(
                    elevator.setpointCommandWithWait(initialStage),
                    wrist.setpointCommandWithWait(wrist.SCORE)
                ).named("Reset Elevator"));
            }
            
            coroutine.await(wrist.setpointCommandWithWait(wrist.SCORE));

            double startTime = Timer.getTimestamp();
            coroutine.fork(endEffector.followSetpointCommand(() -> endEffector.SCORE).withTimeout(Seconds.of(SuperstructureConstants.maxRollerTime.get())));
            while(coralStaged() && Timer.getTimestamp() - startTime < SuperstructureConstants.maxRollerTime.get()) {
                coroutine.yield();
            }

            if(!coralStaged()) {
                coroutine.await(stage());
            }
        }).named("Score");
    }
}
