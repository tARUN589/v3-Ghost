package first.robot.subsystems.superstructure;

import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Degrees;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Mechanism;

import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.end_effector.EndEffector;
import first.robot.subsystems.wrist.Wrist;

public class Superstructure implements Mechanism {
    private final Drive drive;
    private final EndEffector endEffector;
    private final Wrist wrist;

    public Superstructure(Drive drive, EndEffector endEffector, Wrist wrist) {
        this.drive = drive;
        this.endEffector = endEffector;
        this.wrist = wrist;
    }
    
    public void periodic() {
        Logger.recordOutput("End Effector Roller Speed", endEffector.getVelocity().in(RPM));
        Logger.recordOutput("Wrist Position", wrist.getPosition().in(Degrees));
    }

    public void setSuperStructureDefault() {
        endEffector.setDefaultCommand(endEffector.setpointCommand(endEffector.IDLE));
    }
}
