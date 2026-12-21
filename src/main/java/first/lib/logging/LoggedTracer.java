// Copyright (c) 2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package first.lib.logging;

import org.wpilib.units.*;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.*;

/** Utility class for logging code execution times. */
public class LoggedTracer {
	private LoggedTracer() {}

	private static double startTime = -1.0;

	/** Reset the clock. */
	public static void reset() {
		startTime = Timer.getTimestamp();
	}

	/** Save the time elapsed since the last reset or record. */
	public static void record(String epochName) {
		double now = Timer.getTimestamp();
		Telemetry.log(
				"Logged Tracer/" + epochName + " Milliseconds", (now - startTime) * 1000.0);
		startTime = now;
	}
}