package com.pathplanner.lib.trajectory;

import com.pathplanner.lib.path.PathConstraints;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/** The end-to-end tests' reader of a trajectory state's and a module state's protected fields. */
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

  public static double deltaPos(PathPlannerTrajectoryState s) {
    return s.deltaPos;
  }

  public static Rotation2d deltaRot(PathPlannerTrajectoryState s) {
    return s.deltaRot;
  }

  public static SwerveModuleTrajectoryState[] moduleStates(PathPlannerTrajectoryState s) {
    return s.moduleStates;
  }

  public static PathConstraints constraints(PathPlannerTrajectoryState s) {
    return s.constraints;
  }

  public static double waypointRelativePos(PathPlannerTrajectoryState s) {
    return s.waypointRelativePos;
  }
}
