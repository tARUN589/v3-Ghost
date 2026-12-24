package first.robot.subsystems.end_effector;

import first.lib.bases.MotorSubsystem;
import first.lib.io.MotorIO.Setpoint;
import first.lib.io.MotorIOTalonFX;

public class EndEffector extends MotorSubsystem<MotorIOTalonFX> {
    public static final Setpoint IDLE = Setpoint.withNeutralSetpoint();
    public static final Setpoint SCORE = Setpoint.withVoltageSetpoint(EndEffectorConstants.kScoreVoltage);
    public static final Setpoint REVERSE = Setpoint.withVoltageSetpoint(EndEffectorConstants.kReverseVoltage);
    public static final Setpoint SLOW = Setpoint.withVoltageSetpoint(EndEffectorConstants.kSlowVoltage);

    public EndEffector() {
        super(EndEffectorConstants.getMotorIO(), "End Effector");
    }
    
}
