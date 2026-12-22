package first.robot.opmode.teleop;

import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

import first.robot.Robot;

@Teleop
public class Teleop1 extends PeriodicOpMode {
    private final Robot robot;

    public Teleop1(Robot robot) {
        this.robot = robot;
    }
  
  @Override
  public void periodic() {}
}
