package com.pathplanner.lib.trajectory;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/** The end-to-end tests' reader of a module trajectory state's protected fields. */
public final class TrajectoryAccess {
  private TrajectoryAccess() {}

  public static Rotation2d fieldAngle(SwerveModuleTrajectoryState s) {
    return s.fieldAngle;
  }

  public static Translation2d fieldPos(SwerveModuleTrajectoryState s) {
    return s.fieldPos;
  }

  public static double deltaPos(SwerveModuleTrajectoryState s) {
    return s.deltaPos;
  }
}
