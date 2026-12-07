package com.pathplanner.lib.e2e;

import com.pathplanner.lib.util.DriveFeedforwards;
import org.json.simple.JSONArray;
import org.json.simple.JSONObject;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * A first-order robot for the end-to-end tests, the same as the Python tests' FirstOrderRobot.
 *
 * <p>Each step, each commanded velocity is approached through a first-order lag with time constant
 * tau, its change capped by an acceleration limit, and the pose is integrated from the new
 * velocities. A swerve robot takes robot-relative x, y and angular velocities and holds field
 * velocities; a differential robot takes forward and angular velocities. The arithmetic is in the
 * same order as the Python copy's, so both give the same numbers.
 */
public class FirstOrderRobot {
  final boolean holonomic;
  final double tau;
  final double maxAccel;
  final double maxAngularAccel;
  double x;
  double y;
  double theta;
  // Field-relative for swerve; vx forward and vy zero for differential.
  double vx = 0.0;
  double vy = 0.0;
  double omega = 0.0;
  double[] command = {0.0, 0.0, 0.0};
  DriveFeedforwards feedforwards = null;
  int resets = 0;

  FirstOrderRobot(JSONObject spec) {
    holonomic = spec.get("drive").equals("swerve");
    tau = number(spec, "tau", 0.1);
    maxAccel = number(spec, "maxAccel", 8.0);
    maxAngularAccel = number(spec, "maxAngularAccel", 16.0);
    JSONArray start = (JSONArray) spec.get("start");
    if (start != null) {
      x = ((Number) start.get(0)).doubleValue();
      y = ((Number) start.get(1)).doubleValue();
      theta = ((Number) start.get(2)).doubleValue();
    }
  }

  private static double number(JSONObject spec, String key, double fallback) {
    Object v = spec.get(key);
    return v == null ? fallback : ((Number) v).doubleValue();
  }

  private static double approach(
      double current, double target, double dt, double tau, double limit) {
    double change = (target - current) * dt / tau;
    double most = limit * dt;
    if (change > most) {
      change = most;
    } else if (change < -most) {
      change = -most;
    }
    return current + change;
  }

  Pose2d pose() {
    return new Pose2d(x, y, new Rotation2d(theta));
  }

  void resetPose(Pose2d pose) {
    x = pose.getX();
    y = pose.getY();
    theta = pose.getRotation().getRadians();
    resets++;
  }

  ChassisVelocities robotRelativeSpeeds() {
    if (!holonomic) {
      return new ChassisVelocities(vx, 0.0, omega);
    }
    double c = Math.cos(theta);
    double s = Math.sin(theta);
    return new ChassisVelocities(vx * c + vy * s, -vx * s + vy * c, omega);
  }

  void output(ChassisVelocities speeds, DriveFeedforwards ff) {
    command = new double[] {speeds.vx, speeds.vy, speeds.omega};
    feedforwards = ff;
  }

  void step(double dt) {
    double cx = command[0];
    double cy = command[1];
    double comega = command[2];
    if (holonomic) {
      double c = Math.cos(theta);
      double s = Math.sin(theta);
      double targetX = cx * c - cy * s;
      double targetY = cx * s + cy * c;
      vx = approach(vx, targetX, dt, tau, maxAccel);
      vy = approach(vy, targetY, dt, tau, maxAccel);
    } else {
      vx = approach(vx, cx, dt, tau, maxAccel);
    }
    omega = approach(omega, comega, dt, tau, maxAngularAccel);
    if (holonomic) {
      x += vx * dt;
      y += vy * dt;
    } else {
      x += vx * Math.cos(theta) * dt;
      y += vx * Math.sin(theta) * dt;
    }
    theta += omega * dt;
  }
}
