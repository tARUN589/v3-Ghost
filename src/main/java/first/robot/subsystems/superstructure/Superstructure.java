package first.robot.subsystems.superstructure;

import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Mechanism;

import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.elevator.Elevator;
import first.robot.subsystems.elevator.ElevatorConstants;
import first.robot.subsystems.end_effector.EndEffector;
import first.robot.subsystems.wrist.Wrist;

public class Superstructure implements Mechanism {
    private final Drive drive;
    private final EndEffector endEffector;
    private final Wrist wrist;
    private final Elevator elevator;

    public Superstructure(Drive drive, EndEffector endEffector, Wrist wrist, Elevator elevator) {
        this.drive = drive;
        this.endEffector = endEffector;
        this.wrist = wrist;
        this.elevator = elevator;
    }
    
    public void periodic() {
        Logger.recordOutput("End Effector Roller Speed", endEffector.getVelocity().in(RPM), RPM);
        Logger.recordOutput("Wrist Position", wrist.getPosition().in(Degrees), Degrees);
        Logger.recordOutput("Elevator Position", ElevatorConstants.converter.toDistance(elevator.getPosition()).in(Meters), Meters);
        Logger.recordOutput("Elevator Position Rot", elevator.getPosition().in(Rotations), Rotations);
        Logger.recordOutput("Elevator Velocity Rot", elevator.getVelocity().in(RotationsPerSecond), RotationsPerSecond);
    }

    public void setSuperStructureDefault() {
        endEffector.setDefaultCommand(endEffector.setpointCommand(endEffector.IDLE));
    }
}
