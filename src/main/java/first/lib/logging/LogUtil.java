package first.lib.logging;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.trajectory.HolonomicSample;
import org.wpilib.math.trajectory.Trajectory;
import org.wpilib.networktables.DoublePublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StructPublisher;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;

import java.lang.management.GarbageCollectorMXBean;
import java.lang.management.ManagementFactory;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.stream.DoubleStream;

public class LogUtil {
	public static HashMap<String, StructPublisher<Pose2d>> structPublishers2dMap =
			new HashMap<String, StructPublisher<Pose2d>>();
	public static HashMap<String, StructPublisher<Pose3d>> structPublishers3dMap =
			new HashMap<String, StructPublisher<Pose3d>>();
	public static final HashMap<String, DoublePublisher> errorTableMap = new HashMap<>();

	public static final NetworkTable baseLoggingTable = NetworkTableInstance.getDefault().getTable("SmartDashboard");
	public static final NetworkTable errorLoggingTable = baseLoggingTable.getSubTable("Errors");

	public static void timestampError(String _key) {
		DoublePublisher publisher;
		String bufferedKey = _key + " Last Occured Seconds";
		if (errorTableMap.containsKey(bufferedKey)) {
			publisher = errorTableMap.get(bufferedKey);
		} else {
			publisher = errorLoggingTable.getDoubleTopic(bufferedKey).publish();
		}
		publisher.set(Timer.getTimestamp());
		errorTableMap.put(bufferedKey, publisher);
	}

	public static void logPose2d(String loggerName, Pose2d pose) {
		if (structPublishers2dMap.containsKey(loggerName)) {
			structPublishers2dMap.get(loggerName).set(pose);
		} else {
			StructPublisher<Pose2d> publisher = NetworkTableInstance.getDefault()
					.getStructTopic(loggerName, Pose2d.struct)
					.publish();
			structPublishers2dMap.put(loggerName, publisher);
		}
	}

	public static void logPose3d(String loggerName, Pose3d pose) {
		if (structPublishers3dMap.containsKey(loggerName)) {
			structPublishers3dMap.get(loggerName).set(pose);
		} else {
			StructPublisher<Pose3d> publisher = NetworkTableInstance.getDefault()
					.getStructTopic(loggerName, Pose3d.struct)
					.publish();
			structPublishers3dMap.put(loggerName, publisher);
		}
	}

	public static void recordTranslation2d(String key, Translation2d translation) {
		Telemetry.log(key, new double[] {translation.getX(), translation.getY()});
	}

	public static void recordRotation2d(String key, Rotation2d rotation) {
		Telemetry.log(key, rotation.getDegrees());
	}

	public static void recordPose2d(String key, Pose2d... poses) {
		final double[] doubleArray = Arrays.stream(poses)
				.flatMapToDouble(pose -> DoubleStream.of(
						pose.getTranslation().getX(),
						pose.getTranslation().getY(),
						pose.getRotation().getRadians()))
				.toArray();
		Telemetry.log(key, doubleArray);
	}

	public static void recordPose3d(String key, Pose3d... poses) {
		final double[] doubleArray = Arrays.stream(poses)
				.flatMapToDouble(pose -> DoubleStream.of(
						pose.getTranslation().getX(),
						pose.getTranslation().getY(),
						pose.getTranslation().getZ(),
						pose.getRotation().getQuaternion().getW(),
						pose.getRotation().getQuaternion().getX(),
						pose.getRotation().getQuaternion().getY(),
						pose.getRotation().getQuaternion().getZ()))
				.toArray();
		Telemetry.log(key, doubleArray);
	}

	public static void recordTrajectory(String key, Trajectory<HolonomicSample> trajectory) {
	    ArrayList<Pose2d> poses = new ArrayList<>();

        for (int i = 1; i < trajectory.getSamples().size(); i++) {
            poses.add(trajectory.getSamples().get(i).pose);
        }

        recordPose2d(key, poses.toArray(new Pose2d[0]));
	}

	public static void recordTrajectory(String key, choreo.trajectory.Trajectory<?> trajectory) {
		Pose2d[] poses = trajectory.getPoses();
		recordPose2d(key, poses);
	}

	public static final class GcStatsCollector {
		private List<GarbageCollectorMXBean> gcBeans = ManagementFactory.getGarbageCollectorMXBeans();
		private final long[] lastTimes = new long[gcBeans.size()];
		private final long[] lastCounts = new long[gcBeans.size()];

		public void update() {
			long accumTime = 0;
			long accumCounts = 0;
			for (int i = 0; i < gcBeans.size(); i++) {
				long gcTime = gcBeans.get(i).getCollectionTime();
				long gcCount = gcBeans.get(i).getCollectionCount();
				accumTime += gcTime - lastTimes[i];
				accumCounts += gcCount - lastCounts[i];

				lastTimes[i] = gcTime;
				lastCounts[i] = gcCount;
			}

			Telemetry.log("Logged Robot/GCTimeMS", (double) accumTime);
			Telemetry.log("Logged Robot/GCCounts", (double) accumCounts);
		}
	}
}