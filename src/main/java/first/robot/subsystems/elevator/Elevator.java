package first.robot.subsystems.elevator;

import org.wpilib.command3.Command;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;

import first.lib.bases.ServoMotorSubsystem;
import first.lib.io.MotorIOTalonFX;
import first.lib.io.MotorIO.Setpoint;

public class Elevator extends ServoMotorSubsystem<MotorIOTalonFX> {
    public final Setpoint STAGE = Setpoint.withMotionMagicSetpoint(ElevatorConstants.converter.toAngle(ElevatorConstants.kStagePosition));
    public final Setpoint L2 = Setpoint.withMotionMagicSetpoint(ElevatorConstants.converter.toAngle(ElevatorConstants.kL2Position));
    public final Setpoint L3 = Setpoint.withMotionMagicSetpoint(ElevatorConstants.converter.toAngle(ElevatorConstants.kL3Position));
    public final Setpoint L4 = Setpoint.withMotionMagicSetpoint(ElevatorConstants.converter.toAngle(ElevatorConstants.kL4Position));

    public Elevator() {
        super(ElevatorConstants.getMotorIO(), "Elevator", ElevatorConstants.kEpsilonThreshold);
        setCurrentPosition(ElevatorConstants.converter.toAngle(ElevatorConstants.kStartPosition));
    }

    public void setMotionMagicConstraints(AngularVelocity velocity, AngularAcceleration acceleration) {
        io.setDynamicMotionMagicConstraints(velocity, acceleration);
    }

    public void resetMotionMagicConstraints() {
        setMotionMagicConstraints(
            ElevatorConstants.kDefaultCruiseVelocity,
            ElevatorConstants.kDefaultAcceleration);
    }

    public Command setMotionMagicConstraintsCommand(AngularVelocity velocity, AngularAcceleration acceleration) {
        return run(coroutine -> {setMotionMagicConstraints(velocity, acceleration);}).named("Set Motion Magic Constraints");
    }

    public Command resetMotionMagicConstraintsCommand() {
        return run(coroutine -> {this.resetMotionMagicConstraints();}).named("Reset Motion Magic Constraints");
    }
}
