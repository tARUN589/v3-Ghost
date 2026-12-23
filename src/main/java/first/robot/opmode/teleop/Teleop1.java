package first.robot.opmode.teleop;

import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.RadiansPerSecond;

import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import first.robot.Robot;
import first.robot.subsystems.drive.CommandSwerveDrivetrain;
import first.robot.subsystems.drive.Drive;
import first.robot.controlboard.ControlBoardConstants;
import first.robot.subsystems.drive.DriveConstants;
import first.robot.subsystems.superstructure.Superstructure;

@Teleop
public class Teleop1 extends PeriodicOpMode {
  private final Drive drive;
  private final Superstructure superstructure;

  private final SwerveRequest.FieldCentric driveRequest = new SwerveRequest.FieldCentric()
    .withDeadband(DriveConstants.kMaxSpeed.in(MetersPerSecond) * 0.1).withRotationalDeadband(DriveConstants.kMaxAngularRate.in(RadiansPerSecond) * 0.1) // Add a 10% deadband
    .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors

  public Teleop1(Robot robot) {
    this.drive = robot.drive;
    this.superstructure = robot.superstructure;

    drive.getDrivetrain().setDefaultCommand(
      // Drivetrain will execute this command periodically
      drive.getDrivetrain().applyRequest("Default Drive Command", () ->
      driveRequest.withVelocityX(-ControlBoardConstants.mDriverController.getLeftY() * DriveConstants.kMaxSpeed.in(MetersPerSecond)) // Drive forward with negative Y (forward)
                  .withVelocityY(-ControlBoardConstants.mDriverController.getLeftX() * DriveConstants.kMaxSpeed.in(MetersPerSecond)) // Drive left with negative X (left)
                  .withRotationalRate(-ControlBoardConstants.mDriverController.getRightX() * DriveConstants.kMaxAngularRate.in(RadiansPerSecond)).withDeadband(DriveConstants.kMaxSpeed.in(MetersPerSecond) * 0.15).withRotationalDeadband(DriveConstants.kMaxAngularRate.in(RadiansPerSecond)*0.15) // Drive counterclockwise with negative X (left)
      )
    );
  }
  
  @Override
  public void periodic() {}
}
