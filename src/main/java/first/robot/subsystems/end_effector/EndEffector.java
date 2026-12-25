package first.robot.subsystems.end_effector;

import first.lib.bases.MotorSubsystem;
import first.lib.io.MotorIO.Setpoint;
import first.lib.io.MotorIOTalonFX;

public class EndEffector extends MotorSubsystem<MotorIOTalonFX> {
    public final Setpoint IDLE = Setpoint.withNeutralSetpoint();
    public final Setpoint SCORE = Setpoint.withVoltageSetpoint(EndEffectorConstants.kScoreVoltage);
    public final Setpoint REVERSE = Setpoint.withVoltageSetpoint(EndEffectorConstants.kReverseVoltage);
    public final Setpoint SLOW = Setpoint.withVoltageSetpoint(EndEffectorConstants.kSlowVoltage);

    public EndEffector() {
        super(EndEffectorConstants.getMotorIO(), "End Effector");
    }
    
}
