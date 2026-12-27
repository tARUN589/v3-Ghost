// Copyright 2021-2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// version 3 as published by the Free Software Foundation or
// available in the root directory of this project.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.

package first.robot.subsystems.vision;

import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.util.Units;
import first.lib.util.FieldLayout;

import java.util.ArrayList;
import java.util.List;

public class VisionConstants {

  public static Field aprilTagLayout = FieldLayout.kAprilTagMap;

  public static String camera0Name = "Left_Thrifty";
  public static String camera1Name = "Right_Thrifty";
          
  public static Transform3d robotToCamera0 = 
      new Transform3d(
          Units.inchesToMeters(6.414), 
          Units.inchesToMeters(10.769), 
          Units.inchesToMeters(20.2495),
          new Rotation3d(0, 0, Math.toRadians(-15.0)));
  public static Transform3d robotToCamera1 = 
      new Transform3d(
          Units.inchesToMeters(6.414), 
          Units.inchesToMeters(-10.769), 
          Units.inchesToMeters(20.2495),
          new Rotation3d(0, 0, Math.toRadians(15.0)));

  public static double maxAmbiguity = 0.2;
  public static double maxZError = 0.75;
  public static double maxSingleTagDistanceMeters = 3.5;

  public static double linearStdDevBaseline = 0.125;
  public static double angularStdDevBaseline = 0.06;

  public static boolean useVisionRotation = true;
  public static boolean useVisionRotationSingleTag = false;

  public static double[] cameraStdDevFactors =
      new double[] {
        1.0,
        1.0
      };

  public static final List<Integer> singleTagIdsToReject =
      new ArrayList<>() {
        {
          // add(1);
        }
      };
}