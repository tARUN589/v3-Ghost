package first.robot.subsystems.elevator;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.RotationsPerSecondPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Kilograms;

import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Mass;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;

import first.lib.io.MotorIOTalonFX;
import first.lib.io.MotorIOTalonFX.MotorIOTalonFXConfig;
import first.lib.io.MotorIOTalonFXSim;
import first.lib.sim.LinearSim;
import first.lib.sim.LinearSim.LinearSimConstants;
import first.lib.util.Util;
import first.robot.Constants;
import first.robot.Constants.Mode;
import first.robot.Ports;

public class ElevatorConstants {
    public static final Util.DistanceAngleConverter converter = new Util.DistanceAngleConverter(Inches.of((0.25 * 24) / (2 * Math.PI) * 2));

    public static final double kGearing = 25.0;

    public static final Distance kMaxPosition = Meters.of(1.56845);
    public static final Distance kMinPosition = Meters.of(0);
    public static final Distance kArmCarriageOffset = Meters.of(0.3484118);

    public static final Distance kStagePosition = Meters.of(0);
    public static final Distance kL2Position = Meters.of(0.81 - kArmCarriageOffset.in(Meters));
    public static final Distance kL3Position = Meters.of(1.21 - kArmCarriageOffset.in(Meters));
    public static final Distance kL4Position = Meters.of(1.83 - kArmCarriageOffset.in(Meters));
    public static final Distance kStartPosition = kStagePosition;

    public static final Mass kMass = Kilograms.of(9.5);
    public static final AngularVelocity kDefaultCruiseVelocity = RotationsPerSecond.of(3);
	public static final AngularAcceleration kDefaultAcceleration = RotationsPerSecondPerSecond.of(20);

    public static final Angle kEpsilonThreshold = Degrees.of(4);

    public static TalonFXConfiguration getFXConfig() {
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.Slot0.kP = 100.0;
        config.Slot0.kD = 2.0;
        config.Slot0.kS = 0.005;
        config.Slot0.kV = 3.1;
        config.Slot0.kA = 0.005;
        config.Slot0.kG = 0.0625;

        config.Slot0.GravityType = GravityTypeValue.Elevator_Static;
        config.Slot0.StaticFeedforwardSign = StaticFeedforwardSignValue.UseVelocitySign;

		config.MotionMagic.MotionMagicCruiseVelocity = kDefaultCruiseVelocity.in(RotationsPerSecond);
		config.MotionMagic.MotionMagicAcceleration = kDefaultAcceleration.in(RotationsPerSecondPerSecond);

        config.Voltage.PeakForwardVoltage = 12;
        config.Voltage.PeakReverseVoltage = -12;

        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        config.CurrentLimits.SupplyCurrentLimit = 120;

        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.CurrentLimits.StatorCurrentLimit = 80;

        config.Feedback.SensorToMechanismRatio = kGearing;

        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;

        config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = converter.toAngle(kL4Position).in(Rotations);

        config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = converter.toAngle(kStagePosition).in(Rotations);

        return config;

    }

    public static MotorIOTalonFXConfig getIOConfig() {
        MotorIOTalonFXConfig config = new MotorIOTalonFXConfig();
        config.mainConfig = getFXConfig();
        config.mainID = Ports.ELEVATOR.id;
        config.mainBus = Ports.ELEVATOR.bus;
        config.time = Seconds;
        config.unit = Degrees;

        config.followerConfig = getFXConfig();
        config.followerIDs = new int[] {Ports.ELEVATOR_FOLLOWER.id};
        config.followerMotorAlignment = new MotorAlignmentValue[] {MotorAlignmentValue.Opposed};
        config.followerBuses = new CANBus[] {Ports.ELEVATOR_FOLLOWER.bus};
        return config;
    }

    public static MotorIOTalonFX getMotorIO() {
        if (Constants.mode == Mode.SIM) {
            return new MotorIOTalonFXSim(getIOConfig(), new LinearSim(getSimConstants()));
        } else {
            return new MotorIOTalonFX(getIOConfig());
        }
	}

    public static LinearSimConstants getSimConstants() {
		LinearSimConstants simConstants = new LinearSimConstants();
		simConstants.gearing = kGearing;
        simConstants.carriageMass = kMass;
		simConstants.motor = DCMotor.getKrakenX60Foc(2);
		simConstants.maxHeight = kMaxPosition;
		simConstants.minHeight = kMinPosition;
		simConstants.simGravity = true;
		simConstants.startingHeight = kStartPosition;
        simConstants.converter = converter;

		return simConstants;
	}
}
