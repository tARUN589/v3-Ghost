package first.robot.subsystems.wrist;

import org.wpilib.command3.Command;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;

import first.lib.bases.ServoMotorSubsystem;
import first.lib.io.MotorIO.Setpoint;
import first.lib.io.MotorIOTalonFX;

public class Wrist extends ServoMotorSubsystem<MotorIOTalonFX>{
    public static final Setpoint IDLE = Setpoint.withCoastSetpoint();
    public static final Setpoint STAGE = Setpoint.withMotionMagicSetpoint(WristConstants.kStagePosition);
    public static final Setpoint SCORE = Setpoint.withMotionMagicSetpoint(WristConstants.kScorePosition);
    
    public Wrist() {
        super(WristConstants.getMotorIO(), "Wrist", WristConstants.kEpsilonThreshold);
        setCurrentPosition(WristConstants.kStagePosition);
    }

    public void setMotionMagicConstraints(AngularVelocity velocity, AngularAcceleration acceleration) {
        io.setDynamicMotionMagicConstraints(velocity, acceleration);
    }

    public void resetMotionMagicConstraints() {
        setMotionMagicConstraints(
                WristConstants.kDefaultCruiseVelocity,
                WristConstants.kDefaultAcceleration);
    }

    public Command setMotionMagicConstraintsCommand(AngularVelocity velocity, AngularAcceleration acceleration) {
        return run(coroutine -> {setMotionMagicConstraints(velocity, acceleration);}).named("Set Motion Magic Constraints");
    }

    public Command resetMotionMagicConstraintsCommand() {
        return run(coroutine -> {this.resetMotionMagicConstraints();}).named("Reset Motion Magic Constraints");
    }
}
