package first.robot.subsystems.wrist;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.RotationsPerSecondPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.KilogramSquareMeters;

import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;

import first.lib.io.MotorIOTalonFX;
import first.lib.io.MotorIOTalonFX.MotorIOTalonFXConfig;
import first.lib.io.MotorIOTalonFXSim;
import first.lib.sim.PivotSim;
import first.lib.sim.PivotSim.PivotSimConstants;
import first.robot.Ports;
import first.robot.Robot;

public class WristConstants {
    public static final double kGearing = 100.0 / 38.0;

    public static final Angle kStagePosition = Degrees.of(0);
    public static final Angle kScorePosition = Degrees.of(130);
    
    public static final Distance kArmLength = Inches.of(10.5);
    public static final AngularVelocity kDefaultCruiseVelocity = RotationsPerSecond.of(0.6);
	public static final AngularAcceleration kDefaultAcceleration = RotationsPerSecondPerSecond.of(15.0);

    public static final Angle kEpsilonThreshold = Degrees.of(4);

    public static TalonFXConfiguration getFXConfig() {
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.Slot0.kP = 40.0;
        config.Slot0.kD = 0.0;
        config.Slot0.kS = 0.0;
        config.Slot0.kG = 0.7;

        config.Slot0.GravityType = GravityTypeValue.Arm_Cosine;
        config.Slot0.GravityArmPositionOffset = -0.005;
        config.Slot0.StaticFeedforwardSign = StaticFeedforwardSignValue.UseVelocitySign;

		config.MotionMagic.MotionMagicCruiseVelocity = kDefaultCruiseVelocity.in(RotationsPerSecond);
		config.MotionMagic.MotionMagicAcceleration = kDefaultAcceleration.in(RotationsPerSecondPerSecond);

        config.Voltage.PeakForwardVoltage = 12;
        config.Voltage.PeakReverseVoltage = -12;

        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        config.CurrentLimits.SupplyCurrentLimit = 40;

        config.Feedback.SensorToMechanismRatio = kGearing;

        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;

        config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = kScorePosition.in(Rotations);

        config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = kStagePosition.in(Rotations);

        return config;

    }

    public static MotorIOTalonFXConfig getIOConfig() {
        MotorIOTalonFXConfig config = new MotorIOTalonFXConfig();
        config.mainConfig = getFXConfig();
        config.mainID = Ports.WRIST.id;
        config.mainBus = Ports.WRIST.bus;
        config.time = Seconds;
        config.unit = Degrees;
        return config;
    }

    public static MotorIOTalonFX getMotorIO() {
        if (Robot.isReal()) {
            return new MotorIOTalonFX(getIOConfig());
        } else {
            return new MotorIOTalonFXSim(getIOConfig(), new PivotSim(getSimConstants()));
        }
    }

    public static PivotSimConstants getSimConstants() {
		PivotSimConstants simConstants = new PivotSimConstants();
		simConstants.gearing = kGearing;
		simConstants.armLength = kArmLength;
		simConstants.momentOfInertia = KilogramSquareMeters.of(0.0929407639);
		simConstants.motor = DCMotor.getKrakenX60Foc(1);
		simConstants.mechanismMaxHardStop = kScorePosition;
		simConstants.mechanismMinHardStop = kStagePosition;
		simConstants.simGravity = false;
		simConstants.mechanismStartPos = kStagePosition;

		return simConstants;
	}
}
