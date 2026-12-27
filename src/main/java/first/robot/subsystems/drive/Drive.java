package first.robot.subsystems.drive;

import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.RadiansPerSecond;

import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;

import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import choreo.trajectory.SwerveSample;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveOdometry;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.units.Units;
import org.wpilib.units.measure.Time;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;

import first.lib.util.FieldLayout;
import first.robot.Constants;
import first.robot.controlboard.ControlBoardConstants;

public class Drive implements Mechanism {
    /**The most recently read drivetrain state */
    private SwerveDriveState lastReadState;

    /** The swerve drivetrain controller created from tuner constants */
    private final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

    /** The maximum speed of the drivetrain in meters per second at 12V */
    private double MaxSpeed = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);

    /** Telemetry object for keeping drivetrain data */
    private final DriveTelemetry telemetry = new DriveTelemetry(MaxSpeed);

    /** A WPILib Field2d object used to display the robot pose in the dashboard */
    private final Field2d elasticPose = new Field2d();

    private final SwerveDriveOdometry simTruth = new SwerveDriveOdometry(
        getDrivetrain().getKinematics(),
        getDrivetrain().getState().RawHeading,
        getDrivetrain().getState().ModulePositions);

    private volatile Pose2d simTruePose = new Pose2d();
    /**
     * Constructs the Drive subsystem.
     * Initializes drivetrain state tracking and registers telemetry.
     */
    public Drive() {
        lastReadState = drivetrain.getState();
        drivetrain.registerTelemetry(state -> {
            telemetry.telemeterize(state);
            simTruePose = simTruth.update(state.RawHeading, state.ModulePositions);
        });
        Telemetry.log("Drive", this);
        Telemetry.log("Elastic Field 2D", elasticPose);
    }

    /**
     * Returns the {@link CommandSwerveDrivetrain} managed by this subsystem.
     * @return The instance of the drivetrain controller.
     */
    public CommandSwerveDrivetrain getDrivetrain() {
        return drivetrain;
    }

    /**
     * Periodic method that updates the drivetrain state and outputs telemetry to dashboard.
     */
    public void periodic() {
        Logger.recordOutput("Drive/Pose", getPose());
        Logger.recordOutput("Drive/SimTruePose", getSimTruePose());

        lastReadState = drivetrain.getState();
        outputTelemetry();
    }
    /**
     * Outputs telemetry and pose data to SmartDashboard.
     */
    public void outputTelemetry() {
        // telemetry.telemeterize(lastReadState);
        elasticPose.setRobotPose(getPose());
        // energy draw
        // for (SwerveModule<TalonFX, TalonFX, CANcoder> module : getDrivetrain().getModules()) {
        //     Robot.batteryLogger.reportCurrentUsage("Drivebase", module.getDriveMotor().getSupplyCurrent().getValueAsDouble() + module.getSteerMotor().getSupplyCurrent().getValueAsDouble());
        // }
    }

     /**
     * Returns the current drivetrain state.
     * @return the most recent {@link SwerveDriveState}.
     */
    public SwerveDriveState getState() {
        return drivetrain.getState();
    }

    /**
     * Returns the current pose of the robot on the field.
     * @return The robot's pose as a {@link Pose2d}.
     */
    public Pose2d getPose() {
        return lastReadState.Pose;
    }

    public Pose2d getSimTruePose() {
        return simTruth.getPose();
    }

    public Pose2d getLookaheadPose(Time lookaheadTime) {
        ChassisVelocities speeds = getRobotRelativeChassisSpeeds();
        Transform2d speedsPose = new Transform2d(
                            speeds.vx,
                            speeds.vy,
                            Rotation2d.fromRadians(speeds.omega))
                    .times(lookaheadTime.in(Units.Seconds));
        Pose2d lookaheadPose = getPose().transformBy(speedsPose);
        return lookaheadPose;
    }

    public Rotation2d getRotation() {
        return getPose().getRotation();
    }

    public static boolean onOpponentSide(boolean isRedAlliance, Pose2d pose) {
        return (isRedAlliance
                        && pose.getTranslation().getX()
                                < FieldLayout.kFieldLength.in(Units.Meters) / 2 - DriveConstants.kMidlineBuffer)
                || (!isRedAlliance
                        && pose.getTranslation().getX()
                                > FieldLayout.kFieldLength.in(Units.Meters) / 2 + DriveConstants.kMidlineBuffer);
    }
    public boolean onOpponentSide() {
        return onOpponentSide(Constants.isRedAlliance, this.getPose());
    }

    /**
     * Returns the current robot relative chassis speeds
     * @return the most recent {@link ChassisSpeeds}
     */
    public ChassisVelocities getRobotRelativeChassisSpeeds() {
        return getState().Velocity;
    }

    /**
     * Returns the current field relative chassis speeds
     * @return the most reccent {@link ChassisSpeeds}
     */
    public ChassisVelocities getFieldRelativeChassisSpeeds() {
        return new ChassisVelocities(getRobotRelativeChassisSpeeds().vx, getRobotRelativeChassisSpeeds().vy, getRobotRelativeChassisSpeeds().omega).toRobotRelative(getRotation());
    }

    /**
     * Drives the robot robot centric
     * @param speeds
     */
    public void driveRobotCentric(ChassisVelocities speeds){
      getDrivetrain().setControl(
           new SwerveRequest.RobotCentric()
        .withVelocityX(speeds.vx)
        .withVelocityY(speeds.vy)
      .withRotationalRate(speeds.omega)
    );
    }

    public void followChoreoTrajectory(SwerveSample sample) {
		getDrivetrain().setControl(
				DriveConstants.getPIDToPoseRequestUpdater(this, sample.getPose()).apply(DriveConstants.PIDToPoseRequest));
	}

    /**
     * Resets the drivetrain's odometry to a specific pose.
     * @param pose The new pose to reset odometry to.
     */
    public void resetPose(Pose2d pose) {
        getDrivetrain().resetPose(pose);
    }

    public Command resetPoseCmd(Pose2d pose) {
		return run(coroutine -> {
            resetPose(pose);
        }).named("Reset Pose");
	}

    /**
     * Stops all the swerve module motors
     */
    public void stopDrive() {
        for (int i = 0; i < 4; i++ ) {
            drivetrain.getModules()[i].getDriveMotor().stopMotor();
         }
    }

    /**
     * Applies a swerve request that sets the swerve drive module states to point inward on the robot in an "X" fashion, creating a natural brake which will oppose any motion.
     * @return the command that brakes the swerve
     */
    public Command brake() {
        return this.getDrivetrain().applyRequest(() -> new SwerveRequest.SwerveDriveBrake());
    }

    /**
     * Sets zero velocity
     * @return command
     */
    public Command stopDrivetrain() {
      return run(coroutine -> {
        getDrivetrain().setControl(new SwerveRequest.ApplyRobotVelocity().withVelocity(new ChassisVelocities(0, 0, 0)));
      }).named("Stop Drivetrain");
    }

    public void stopAtCurrentModuleAngles() {
      SwerveModuleVelocity[] moduleStates = getState().ModuleVelocities;
      SwerveModuleVelocity[] moduleTargets = new SwerveModuleVelocity[moduleStates.length];

      for (int i = 0; i < moduleStates.length; i++) {
        moduleTargets[i] = new SwerveModuleVelocity(0.0, moduleStates[i].angle);
      }

      drivetrain.setControl((parameters, modules) -> {
        for (int i = 0; i < modules.length; i++) {
          modules[i].apply(new SwerveModule.ModuleRequest().withVelocity(moduleTargets[i]));
        }
        return StatusCode.OK;
      });
    }

    private final SwerveRequest.FieldCentric defaultDriveRequest = new SwerveRequest.FieldCentric()
    .withDeadband(DriveConstants.kMaxSpeed.in(MetersPerSecond) * 0.1).withRotationalDeadband(DriveConstants.kMaxAngularRate.in(RadiansPerSecond) * 0.1) // Add a 10% deadband
    .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors

    public void setDriveDefault() {
        getDrivetrain().setDefaultCommand(
            // Drivetrain will execute this command periodically
            getDrivetrain().applyRequest("Default Drive Command", () ->
            defaultDriveRequest.withVelocityX(-ControlBoardConstants.mDriverController.getLeftY() * DriveConstants.kMaxSpeed.in(MetersPerSecond)) // Drive forward with negative Y (forward)
                .withVelocityY(-ControlBoardConstants.mDriverController.getLeftX() * DriveConstants.kMaxSpeed.in(MetersPerSecond)) // Drive left with negative X (left)
                .withRotationalRate(-ControlBoardConstants.mDriverController.getRightX() * DriveConstants.kMaxAngularRate.in(RadiansPerSecond)).withDeadband(DriveConstants.kMaxSpeed.in(MetersPerSecond) * 0.15).withRotationalDeadband(DriveConstants.kMaxAngularRate.in(RadiansPerSecond)*0.15) // Drive counterclockwise with negative X (left)
            )
        );
    }
}
