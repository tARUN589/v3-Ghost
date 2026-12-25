package first.robot.opmode.teleop;

import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

import first.robot.Robot;
import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.superstructure.Superstructure;

@Teleop
public class Teleop1 extends PeriodicOpMode {
  private final Drive drive;
  private final Superstructure superstructure;

  public Teleop1(Robot robot) {
    this.drive = robot.drive;
    this.superstructure = robot.superstructure;

    drive.setDriveDefault();
    superstructure.setSuperStructureDefault();

    robot.controlBoard.configureBindings();
  }
  
  @Override
  public void periodic() {}
}
