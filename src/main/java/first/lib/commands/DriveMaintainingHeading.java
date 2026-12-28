package first.lib.commands;

import java.util.Optional;
import java.util.Set;
import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveRequest;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.Units;
import org.wpilib.framework.RobotBase;
import org.wpilib.system.Timer;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;

import first.lib.util.MathHelpers;
import first.robot.Robot;
import first.robot.Constants;
import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.drive.DriveConstants;
import first.robot.subsystems.superstructure.Superstructure;

public class DriveMaintainingHeading implements Command{
    public DriveMaintainingHeading(
        Drive drivetrain,
        Superstructure superstructure,
        DoubleSupplier throttle,
        DoubleSupplier strafe,
        DoubleSupplier turn,
        DoubleSupplier epsilon
        ) 
    {
        mDrivetrain = drivetrain;
        mSuperstructure = superstructure;
        mThrottleSupplier = throttle;
        mStrafeSupplier = strafe;
        mTurnSupplier = turn;
        mEpsilonSupplier = epsilon;

        driveWithHeading.HeadingController.setPID(
            DriveConstants.kHeadingLockControllerP,
            DriveConstants.kHeadingLockControllerI,
            DriveConstants.kHeadingLockControllerD
        );

        if (Robot.isSimulation()) {
            driveNoHeading.DriveRequestType = SwerveModule.DriveRequestType.OpenLoopVoltage;
            driveWithHeading.DriveRequestType = SwerveModule.DriveRequestType.OpenLoopVoltage;
        }
    }

    protected Drive mDrivetrain;
    protected Superstructure mSuperstructure;
    private final DoubleSupplier mThrottleSupplier;
    private final DoubleSupplier mStrafeSupplier;
    private final DoubleSupplier mTurnSupplier;
    public final DoubleSupplier mEpsilonSupplier;
    private Optional<Rotation2d> mHeadingSetpoint = Optional.empty();
    private double mJoystickLastTouched = -1;
    
    private final SwerveRequest.FieldCentric driveNoHeading = 
        new SwerveRequest.FieldCentric()
            .withDeadband(
                DriveConstants.kMaxSpeed.times(DriveConstants.kDriveJoystickDeadband)
            )
            .withRotationalDeadband(
                DriveConstants.kMaxAngularRate.times(DriveConstants.kSteerJoystickDeadband)
            )
            .withDriveRequestType(SwerveModule.DriveRequestType.Velocity);
    private final SwerveRequest.FieldCentricFacingAngle driveWithHeading = 
        new SwerveRequest.FieldCentricFacingAngle()
        .withDeadband(DriveConstants.kMaxSpeed.times(DriveConstants.kDriveJoystickDeadband))
        .withDriveRequestType(SwerveModule.DriveRequestType.Velocity);
    private final SwerveRequest.Idle idleRequest = new SwerveRequest.Idle();

    @Override
    public String name() {
        return "Swerve Drive Maintain Heading";
    }

    @Override
    public Set<Mechanism> requirements() {
        return Set.of(mDrivetrain.getDrivetrain());
    }

    @Override
    public void run(Coroutine coroutine) {
        mHeadingSetpoint = Optional.empty();

        while(true) {
            double throttle = mThrottleSupplier.getAsDouble() * DriveConstants.kMaxSpeed.in(Units.MetersPerSecond);
            double strafe = mStrafeSupplier.getAsDouble() * DriveConstants.kMaxSpeed.in(Units.MetersPerSecond);
            double turnFieldFrame = mTurnSupplier.getAsDouble();
            double epsilon = mEpsilonSupplier.getAsDouble();
            double throttleFieldFrame = -throttle;
            double strafeFieldFrame = -strafe;
            double translationDeadband =
                DriveConstants.kMaxSpeed.times(DriveConstants.kDriveJoystickDeadband).in(Units.MetersPerSecond);
            boolean hasTranslationInput =
                    Math.abs(throttleFieldFrame) > translationDeadband
                    || Math.abs(strafeFieldFrame) > translationDeadband;
            boolean hasTurnInput = Math.abs(turnFieldFrame) > DriveConstants.kSteerJoystickDeadband;

            if (!RobotBase.isTeleopEnabled()) {
                mDrivetrain.getDrivetrain().setControl(idleRequest);
                mHeadingSetpoint = Optional.empty();
                return;
            }

            if (hasTurnInput) {
                mJoystickLastTouched = Timer.getTimestamp();
            }

            if (hasTurnInput
                    || (MathHelpers.epsilonEquals(mJoystickLastTouched, Timer.getTimestamp(), epsilon)
                            && Math.abs(mDrivetrain.getRobotRelativeChassisSpeeds().omega)
                            > Math.toRadians(10))) {
                
                mDrivetrain.getDrivetrain().setControl(
                        (driveNoHeading
                                .withVelocityX(throttleFieldFrame)
                                .withVelocityY(strafeFieldFrame)
                                .withRotationalRate(
                                        turnFieldFrame
                                                * DriveConstants.kMaxAngularRate.in(Units.RadiansPerSecond))));
                mHeadingSetpoint = Optional.empty();
            } else {
                if (mHeadingSetpoint.isEmpty()) {
                    mHeadingSetpoint =
                            Optional.of(mDrivetrain.getPose().getRotation());
                } else {
                    if (!hasTranslationInput) {
                        mDrivetrain.getDrivetrain().setControl(idleRequest);
                    } else {
                        mDrivetrain.getDrivetrain().setControl(
                                driveNoHeading
                                    .withVelocityX(throttleFieldFrame)
                                    .withVelocityY(strafeFieldFrame)
                                    .withRotationalRate(
                                            turnFieldFrame
                                                    * DriveConstants.kMaxAngularRate.in(Units.RadiansPerSecond)));
                    }
                }
            }

            coroutine.yield();
        }
    }
}
