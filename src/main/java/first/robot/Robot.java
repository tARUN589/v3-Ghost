// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import java.util.Optional;

import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.tunable.TunableRegistry;

import first.lib.commands.DriveMaintainingHeading;
import first.robot.Constants.Mode;
import first.robot.controlboard.ControlBoard;
import first.robot.controlboard.ControlBoardConstants;
import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.elevator.Elevator;
import first.robot.subsystems.end_effector.EndEffector;
import first.robot.subsystems.superstructure.Superstructure;
import first.robot.subsystems.vision.Vision;
import first.robot.subsystems.vision.VisionConstants;
import first.robot.subsystems.vision.VisionIOPhotonVision;
import first.robot.subsystems.vision.VisionIOPhotonVisionSim;
import first.robot.subsystems.wrist.Wrist;

public class Robot extends LoggedOpModeRobot {
  public final Drive drive = new Drive();
  private final EndEffector endEffector = new EndEffector();
  private final Wrist wrist = new Wrist();
  private final Elevator elevator = new Elevator();
  private final Vision vision = new Vision(
        drive.getDrivetrain().getVisionConsumer(),
        (Robot.isSimulation())
          ? new VisionIOPhotonVisionSim(VisionConstants.camera0Name, VisionConstants.robotToCamera0, drive::getSimTruePose)
          : new VisionIOPhotonVision(VisionConstants.camera0Name, VisionConstants.robotToCamera0, drive::getPose),
        (Robot.isSimulation())
          ? new VisionIOPhotonVisionSim(VisionConstants.camera1Name, VisionConstants.robotToCamera1, drive::getSimTruePose)
          : new VisionIOPhotonVision(VisionConstants.camera1Name, VisionConstants.robotToCamera1, drive::getPose)
  );
 
  public final Superstructure superstructure = new Superstructure(drive, endEffector, wrist, elevator, vision);

  public final ControlBoard controlBoard = new ControlBoard(drive, endEffector, wrist, elevator, vision, superstructure);

  public Robot() {

    Logger.recordMetadata("Name", "v3 Ghost");

    switch (Constants.mode) {
      case REAL:
        Logger.addDataReceiver(new WPILOGWriter()); // Log to a USB stick ("/U/logs")
        Logger.addDataReceiver(new NT4Publisher()); // Publish data to NetworkTables
        break;
      case SIM:
        Logger.addDataReceiver(new WPILOGWriter()); // Log to a USB stick ("/U/logs")
        Logger.addDataReceiver(new NT4Publisher()); // Publish data to NetworkTables
        break;
      case REPLAY:
        setUseTiming(false); // Run as fast as possible
        String logPath = LogFileUtil.findReplayLog(); // Pull the replay log from AdvantageScope (or prompt the user)
        Logger.setReplaySource(new WPILOGReader(logPath)); // Read replay log
        Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim"))); // Save outputs to a new log
        break;
    }

    Logger.start();
  }

  @Override
  public void robotPeriodic() {
    Scheduler.getDefault().run();
    TunableRegistry.update();
    Logger.recordOutput("Scheduler", Scheduler.proto, Scheduler.getDefault());

    drive.periodic();
    vision.periodic();
    superstructure.periodic();
  }

  @Override
  public void disabledPeriodic() {
    if (MatchState.getAlliance().isPresent()) {
			Constants.isRedAlliance = MatchState.getAlliance().equals(Optional.of(Alliance.RED));
		} else {
			Constants.isRedAlliance =
					DriverStationSim.getAllianceStationId().equals(AllianceStationID.RED_1)
					|| DriverStationSim.getAllianceStationId().equals(AllianceStationID.RED_2)
					|| DriverStationSim.getAllianceStationId().equals(AllianceStationID.RED_3);
		}
  }

  public void setDriveDefault() {
        drive.getDrivetrain().setDefaultCommand(
            // Drivetrain will execute this command periodically
            new DriveMaintainingHeading(
              drive, 
              superstructure, 
              () -> ControlBoardConstants.mDriverController.getLeftY(), 
              () -> ControlBoardConstants.mDriverController.getLeftX(), 
              () -> -ControlBoardConstants.mDriverController.getRightX(), 
              () -> superstructure.maintainHeadingEpsilon
            )
        );
  }
}
