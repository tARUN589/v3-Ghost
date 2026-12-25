package first.robot.subsystems.end_effector;

import static org.wpilib.units.Units.Minute;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.Volts;

import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Voltage;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import first.lib.io.MotorIOTalonFX;
import first.lib.io.MotorIOTalonFX.MotorIOTalonFXConfig;
import first.lib.io.MotorIOTalonFXSim;
import first.lib.sim.RollerSim;
import first.lib.sim.RollerSim.RollerSimConstants;
import first.robot.Constants;
import first.robot.Constants.Mode;
import first.robot.Ports;
import first.robot.Robot;

public class EndEffectorConstants {
    private static final double kGearing = 24.0 / 18.0;

    public static final Voltage kScoreVoltage = Volts.of(4.0);
    public static final Voltage kReverseVoltage = Volts.of(-3.5);
    public static final Voltage kSlowVoltage = Volts.of(2.0);

    public static TalonFXConfiguration getFXConfig() {
        TalonFXConfiguration config = new TalonFXConfiguration();

        config.CurrentLimits.StatorCurrentLimitEnable = Robot.isReal();
        config.CurrentLimits.StatorCurrentLimit = 100;

        config.CurrentLimits.SupplyCurrentLimitEnable = Robot.isReal();
		config.CurrentLimits.SupplyCurrentLimit = 70.0;
		config.CurrentLimits.SupplyCurrentLowerLimit = 60.0;
		config.CurrentLimits.SupplyCurrentLowerTime = 0.3;

		config.Voltage.PeakForwardVoltage = 12.0;
		config.Voltage.PeakReverseVoltage = -12.0;

		config.Feedback.SensorToMechanismRatio = kGearing;

		config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

        config.MotorOutput.NeutralMode = NeutralModeValue.Coast;

		return config;
    }
 
    public static MotorIOTalonFXConfig getIOConfig() {
        MotorIOTalonFXConfig config = new MotorIOTalonFXConfig();
        config.mainConfig = getFXConfig();
        config.time = Minute;
        config.unit = Rotations;
        config.mainID = Ports.END_EFFECTOR.id;
        config.mainBus = Ports.END_EFFECTOR.bus;

        config.followerConfig = getFXConfig();
        config.followerIDs = new int[] {Ports.END_EFFECTOR_FOLLOWER.id};
        config.followerMotorAlignment = new MotorAlignmentValue[] {MotorAlignmentValue.Aligned};
        config.followerBuses = new CANBus[] {Ports.END_EFFECTOR_FOLLOWER.bus};
        return config;
    }

    public static MotorIOTalonFX getMotorIO() {
        if (Constants.mode == Mode.SIM) {
            return new MotorIOTalonFXSim(getIOConfig(), new RollerSim(getSimConstants()));
        } else {
            return new MotorIOTalonFX(getIOConfig());
        }
	}

    public static RollerSimConstants getSimConstants() {
		RollerSimConstants simConstants = new RollerSimConstants();

		simConstants.motor = new DCMotor(
				12, 4.05, 275, 1.4, org.wpilib.math.util.Units.rotationsPerMinuteToRadiansPerSecond(7530), 1);
		simConstants.gearing = kGearing;
		simConstants.momentOfInertia = 0.0001053503; 

		return simConstants;
	}
}
