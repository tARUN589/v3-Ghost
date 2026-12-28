package first.lib.commands;

import com.ctre.phoenix6.swerve.SwerveRequest;

import org.wpilib.math.util.MathUtil;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.units.Units;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Time;
import org.wpilib.system.Timer;

import java.util.Set;

import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;

import first.lib.logging.LogUtil;
import first.lib.util.DelayedBoolean;
import first.lib.util.SynchronousPIDF;
import first.lib.util.Util;
import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.drive.DriveConstants;
import first.robot.subsystems.superstructure.Superstructure;
import first.robot.subsystems.superstructure.SuperstructureConstants;

public class PIDToPoseCommand implements Command {
    Drive drive;
    Superstructure superstructure;
    Pose2d finalPose;
    Rotation2d targetRotation;
    Distance epsilonDist;
    Angle epsilonAngle;
    Util.Pose2dTimeInterpolable interpolable;
    DelayedBoolean atTarget;
    boolean isAuto;
    SynchronousPIDF translationController;
    SynchronousPIDF headingController;

    public PIDToPoseCommand(
            Drive drive,
            Superstructure superstructure,
            Pose2d finalPose,
            Distance epsilonDist,
            Angle epsilonAngle,
            Time delayTime,
            Rotation2d targetRotation,
            SynchronousPIDF translationController,
            SynchronousPIDF headingController) {

        this.drive = drive;
        this.superstructure = superstructure;
        this.finalPose = finalPose;
		this.epsilonDist = epsilonDist;
		this.epsilonAngle = epsilonAngle;
		this.targetRotation = targetRotation.plus(Rotation2d.k180deg);
		this.translationController = translationController;
		this.headingController = headingController;

        atTarget = new DelayedBoolean(Timer.getTimestamp(), delayTime.in(Units.Seconds));
    }

    public PIDToPoseCommand(
            Drive drive,
            Superstructure superstructure,
			Pose2d finalPose,
			Distance epsilonDist,
			Angle epsilonAngle,
			Time delayTime,
			SynchronousPIDF translationController,
			SynchronousPIDF headingController) {
        this(
                drive,
                superstructure,
                finalPose,
                epsilonDist,
                epsilonAngle,
                delayTime,
                finalPose.getRotation(),
                translationController,
                headingController);
    }

    public PIDToPoseCommand(
            Drive drive,
            Superstructure superstructure,
            Pose2d finalPose,
            Time delayTime,
            Rotation2d targetRotation,
            SynchronousPIDF translationController,
            SynchronousPIDF headingController) {
        this(
                drive,
                superstructure,
                finalPose,
                Units.Centimeters.of(4),
                Units.Degrees.of(.8),
                delayTime,
                targetRotation,
                translationController,
                headingController);
    }

    public PIDToPoseCommand(
            Drive drive,
            Superstructure superstructure,
			Pose2d finalPose,
			Time delayTime,
			SynchronousPIDF translationController,
			SynchronousPIDF headingController) {
		this(drive, superstructure, finalPose, delayTime, finalPose.getRotation(), translationController, headingController);
	}

    /**
	 * Boolean param was added to avoid confusion with the constructor that would transform a scoring pose from a branch.
	 * For example, this is used for our auto align to L1.
	 */
	public PIDToPoseCommand(Drive drive, Superstructure superstructure, Pose2d rawEndPose, boolean useRaw) {
		this(
                drive,
                superstructure,
				rawEndPose.transformBy(new Transform2d(new Translation2d(), Rotation2d.k180deg)),
				SuperstructureConstants.getAutoAlignScoringDistanceEpsilon(),
				SuperstructureConstants.getAutoAlignScoringAngleEpsilon(),
				SuperstructureConstants.getAutoAlignScoringDelay(),
				rawEndPose.getRotation(),
				DriveConstants.mAutoAlignTranslationController,
				DriveConstants.mAutoAlignHeadingController);
	}

    public PIDToPoseCommand(
            Drive drive,
            Superstructure superstructure,
			Pose2d finalPose,
			Distance epsilonDist,
			Angle epsilonAngle,
			SynchronousPIDF translationController,
			SynchronousPIDF headingController) {
		this(
                drive,
                superstructure,
				finalPose,
				epsilonDist,
				epsilonAngle,
				Units.Seconds.of(0.0),
				finalPose.getRotation(),
				translationController,
				headingController);
	}

    public PIDToPoseCommand(
			Drive drive, Superstructure superstructure, Pose2d finalPose, SynchronousPIDF translationController, SynchronousPIDF headingController) {
		this(drive, superstructure, finalPose, Units.Seconds.of(0.00), translationController, headingController);
	}

	public PIDToPoseCommand(Drive drive, Superstructure superstructure, Pose2d finalPose) {
		this(drive, superstructure, finalPose, DriveConstants.mAutoAlignTranslationController, DriveConstants.mAutoAlignHeadingController);
	}

	public PIDToPoseCommand(Drive drive, Superstructure superstructure, Pose2d finalPose, Distance epsilonDist, Angle epsilonAngle) {
		this(drive, superstructure, finalPose, epsilonDist, epsilonAngle, DriveConstants.mAutoAlignTranslationController, DriveConstants.mAutoAlignHeadingController);
	}

	public PIDToPoseCommand(Drive drive, Superstructure superstructure, Pose2d finalPose, Distance epsilonDist, Angle epsilonAngle, SynchronousPIDF translationController) {
		this(drive, superstructure, finalPose, epsilonDist, epsilonAngle, translationController, DriveConstants.mAutoAlignHeadingController);
	}

    /* AUTO ALIGN PID TO POSE COMMANDS */
	

    public PIDToPoseCommand(Drive drive, Superstructure superstructure, Pose2d finalPose, SynchronousPIDF translationController) {
		this(drive, superstructure, finalPose, translationController, DriveConstants.mAutoAlignHeadingController);
	}

	@Override
	public String name() {
		return "PID to Pose Command";
	}

	@Override
	public Set<Mechanism> requirements() {
		return Set.of(drive.getDrivetrain());
	}

	@Override
	public void run(Coroutine coroutine) {
		if (superstructure != null) {
            superstructure.setPathFollowing(true);
        }

		while (!atEndPose()) {
			LogUtil.recordPose2d("Auto Align PID/Final Pose", finalPose);
			drive.getDrivetrain().setControl(DriveConstants.getPIDToPoseRequestUpdater(drive, finalPose, translationController, headingController).apply(DriveConstants.PIDToPoseRequest));
			
			coroutine.yield();
		}

		superstructure.setPathFollowing(false);
		drive.getDrivetrain().setControl(new SwerveRequest.ApplyRobotVelocity());
	}

	@Override
	public void onCancel() {
    	superstructure.setPathFollowing(false);
    	drive.getDrivetrain().setControl(new SwerveRequest.ApplyRobotVelocity());
	}

    public boolean atEndPose() {
		Pose2d currentPose = drive.getPose();

		boolean complete = atTarget.update(
				Timer.getTimestamp(),
				currentPose.getTranslation().getDistance(finalPose.getTranslation()) < epsilonDist.in(Units.Meters)
						&& MathUtil.angleModulus(Math.abs(currentPose
										.getRotation()
										.minus(finalPose.getRotation())
										.getRadians()))
								< epsilonAngle.in(Units.Radians));

		// SmartDashboard.putBoolean("Auto Align PID/Completed", complete);
		// SmartDashboard.putBoolean(
		// 		"Auto Align PID/Translation Completed",
		// 		currentPose.getTranslation().getDistance(finalPose.getTranslation()) < epsilonDist.in(Units.Meters));
		// SmartDashboard.putBoolean(
		// 		"Auto Align PID/Rotation Completed",
		// 		MathUtil.angleModulus(Math.abs(currentPose
		// 						.getRotation()
		// 						.minus(finalPose.getRotation())
		// 						.getRadians()))
		// 				< epsilonAngle.in(Units.Radians));
		// SmartDashboard.putNumber(
		// 		"Auto Align PID/Distance Away Inches",
		// 		currentPose.getTranslation().getDistance(finalPose.getTranslation()) * 39.37);

		return complete;
	}

    public Distance distanceFromEnd() {
		return Units.Meters.of(drive
				.getPose()
				.getTranslation()
				.minus(finalPose.getTranslation())
				.getNorm());
	}

    public Superstructure getSuperstructure() {
        return superstructure;
    }
}
