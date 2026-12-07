package com.pathplanner.lib.e2e;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.controllers.PPLTVController;
import com.pathplanner.lib.controllers.PathFollowingController;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPoint;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import com.pathplanner.lib.util.DriveFeedforwards;
import com.pathplanner.lib.util.PPLibTesting;
import java.io.File;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import org.json.simple.JSONArray;
import org.json.simple.JSONObject;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Subsystem;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

/**
 * Runs a scenario in the Java library and returns its trace, the same as the Python tests' runner
 * does in the Python library.
 *
 * <p>A scenario is a JSON file: the project whose src/main/deploy holds the files the library
 * reads, the robot, and the steps. Each step is an operation the runner performs; what it records
 * goes into the trace as [label, value] records, a value being a number, a string, a boolean, null
 * or a list of them.
 */
public class ScenarioRunner {
  static final double DT = 0.02;

  private final JSONObject scenario;
  private final File project;
  private final JSONArray trace = new JSONArray();
  private final Map<String, Object> objects = new HashMap<>();
  private final FirstOrderRobot robot;
  private RobotConfig config;
  private int cycle = 0;
  private boolean flip = false;

  ScenarioRunner(JSONObject scenario, File root) {
    this.scenario = scenario;
    this.project = new File(root, (String) scenario.get("project"));
    this.robot = new FirstOrderRobot((JSONObject) scenario.get("robot"));
  }

  @SuppressWarnings("unchecked")
  static JSONArray list(Object... values) {
    JSONArray array = new JSONArray();
    for (Object v : values) {
      array.add(value(v));
    }
    return array;
  }

  /** The value recorded for v: numbers, strings, booleans, null and lists of them. */
  @SuppressWarnings("unchecked")
  static Object value(Object v) {
    if (v == null || v instanceof Boolean || v instanceof String) {
      return v;
    }
    if (v instanceof Number n) {
      double d = n.doubleValue();
      if (Double.isNaN(d)) {
        return "NaN";
      }
      if (Double.isInfinite(d)) {
        return d > 0 ? "Infinity" : "-Infinity";
      }
      return d;
    }
    if (v instanceof Pose2d p) {
      return list(p.getX(), p.getY(), p.getRotation().getRadians());
    }
    if (v instanceof Translation2d t) {
      return list(t.getX(), t.getY());
    }
    if (v instanceof Rotation2d r) {
      return r.getRadians();
    }
    if (v instanceof ChassisVelocities s) {
      return list(s.vx, s.vy, s.omega);
    }
    if (v instanceof double[] a) {
      JSONArray array = new JSONArray();
      for (double d : a) {
        array.add(value(d));
      }
      return array;
    }
    if (v instanceof Object[] a) {
      return list(a);
    }
    if (v instanceof List<?> l) {
      return list(l.toArray());
    }
    throw new IllegalArgumentException("No recorded value for " + v.getClass().getName());
  }

  static Object feedforwards(DriveFeedforwards ff) {
    if (ff == null) {
      return null;
    }
    return list(
        ff.accelerationsMPSSq(),
        ff.linearForcesNewtons(),
        ff.torqueCurrentsAmps(),
        ff.robotRelativeForcesXNewtons(),
        ff.robotRelativeForcesYNewtons());
  }

  static Object trajectoryState(PathPlannerTrajectoryState s) {
    return list(
        s.timeSeconds,
        s.pose,
        s.fieldSpeeds,
        s.linearVelocity,
        s.heading,
        feedforwards(s.feedforwards));
  }

  /** Puts the library's and the scheduler's static state back as it was at class load. */
  static void resetLibrary() {
    CommandScheduler scheduler = CommandScheduler.getInstance();
    scheduler.cancelAll();
    scheduler.unregisterAllSubsystems();
    scheduler.getActiveButtonLoop().clear();
    scheduler.getDefaultButtonLoop().clear();
    PPLibTesting.resetForTesting();
    PathPlannerPath.clearCache();
  }

  @SuppressWarnings("unchecked")
  private void record(String label, Object v) {
    JSONArray r = new JSONArray();
    r.add(label);
    r.add(value(v));
    trace.add(r);
  }

  private static double number(JSONObject step, String key, double fallback) {
    Object v = step.get(key);
    return v == null ? fallback : ((Number) v).doubleValue();
  }

  private static double[] numbers(Object array) {
    JSONArray a = (JSONArray) array;
    double[] d = new double[a.size()];
    for (int i = 0; i < d.length; i++) {
      d[i] = ((Number) a.get(i)).doubleValue();
    }
    return d;
  }

  JSONArray run() throws Exception {
    String userDir = System.getProperty("user.dir");
    // WPILib's simulated deploy directory is user.dir's src/main/deploy.
    System.setProperty("user.dir", project.getPath());
    HAL.initialize();
    resetLibrary();
    SimHooks.pauseTiming();
    DriverStationSim.setEnabled(true);
    DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
    DriverStationSim.notifyNewData();
    try {
      for (Object s : (JSONArray) scenario.get("steps")) {
        JSONObject step = (JSONObject) s;
        perform((String) step.get("op"), step);
      }
    } finally {
      resetLibrary();
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      SimHooks.resumeTiming();
      System.setProperty("user.dir", userDir);
    }
    return trace;
  }

  private void perform(String op, JSONObject step) throws Exception {
    switch (op) {
      case "config" -> config();
      case "path" -> path(step);
      case "trajectory" -> trajectory(step);
      case "autoBuilder" -> autoBuilder(step);
      case "followPath" -> followPath(step);
      case "run" -> run(step);
      case "command" -> {
        double[] c = numbers(step.get("speeds"));
        robot.output(new ChassisVelocities(c[0], c[1], c[2]), null);
      }
      case "scheduled" ->
          record("scheduled", ((Command) objects.get(step.get("command"))).isScheduled());
      default -> throw new IllegalArgumentException("Unknown op " + op);
    }
  }

  private void config() throws Exception {
    RobotConfig c = RobotConfig.fromGUISettings();
    config = c;
    var m = c.moduleConfig;
    record(
        "config",
        list(
            c.massKG,
            c.MOI,
            c.isHolonomic,
            (double) c.numModules,
            c.moduleLocations,
            c.modulePivotDistance,
            c.wheelFrictionForce,
            c.maxTorqueFriction,
            m.wheelRadiusMeters,
            m.maxDriveVelocityMPS,
            m.wheelCOF,
            m.driveCurrentLimit,
            m.maxDriveVelocityRadPerSec,
            m.torqueLoss));
  }

  @SuppressWarnings("unchecked")
  private void path(JSONObject step) throws Exception {
    String name = (String) step.get("name");
    PathPlannerPath path;
    if (Boolean.TRUE.equals(step.get("choreo"))) {
      path =
          step.containsKey("split")
              ? PathPlannerPath.fromChoreoTrajectory(name, ((Number) step.get("split")).intValue())
              : PathPlannerPath.fromChoreoTrajectory(name);
    } else {
      path = PathPlannerPath.fromPathFile(name);
    }
    objects.put((String) step.getOrDefault("as", name), path);
    JSONArray points = new JSONArray();
    for (PathPoint p : path.getAllPathPoints()) {
      points.add(list(p.position.getX(), p.position.getY(), p.distanceAlongPath, p.maxV));
    }
    record("path.points", points);
  }

  @SuppressWarnings("unchecked")
  private void trajectory(JSONObject step) {
    PathPlannerPath path = (PathPlannerPath) objects.get(step.get("path"));
    double[] start = step.containsKey("start") ? numbers(step.get("start")) : new double[3];
    ChassisVelocities speeds = new ChassisVelocities(start[0], start[1], start[2]);
    Object r = step.getOrDefault("rotation", "ideal");
    Rotation2d rotation =
        r.equals("ideal")
            ? path.getIdealStartingState().rotation()
            : new Rotation2d(((Number) r).doubleValue());
    PathPlannerTrajectory t = path.generateTrajectory(speeds, rotation, config);
    objects.put((String) step.getOrDefault("as", "trajectory"), t);
    JSONArray states = new JSONArray();
    for (PathPlannerTrajectoryState s : t.getStates()) {
      states.add(trajectoryState(s));
    }
    record("trajectory.states", states);
  }

  private void autoBuilder(JSONObject step) {
    JSONObject spec = (JSONObject) step.get("controller");
    PathFollowingController controller;
    if (spec.get("type").equals("holonomic")) {
      double[] t = numbers(spec.get("translation"));
      double[] r = numbers(spec.get("rotation"));
      controller =
          new PPHolonomicDriveController(
              new PIDConstants(t[0], t[1], t[2]), new PIDConstants(r[0], r[1], r[2]));
    } else {
      controller = new PPLTVController(DT);
    }
    flip = Boolean.TRUE.equals(step.get("flip"));
    Subsystem drive = new Subsystem() {};
    objects.put("drive", drive);
    AutoBuilder.configure(
        robot::pose,
        robot::resetPose,
        robot::robotRelativeSpeeds,
        robot::output,
        controller,
        config,
        () -> flip,
        drive);
  }

  private void followPath(JSONObject step) {
    Command command = AutoBuilder.followPath((PathPlannerPath) objects.get(step.get("path")));
    objects.put((String) step.getOrDefault("as", "command"), command);
    CommandScheduler.getInstance().schedule(command);
  }

  private void run(JSONObject step) {
    int every = (int) number(step, "every", 1);
    int cycles = (int) Math.round(((Number) step.get("seconds")).doubleValue() / DT);
    CommandScheduler scheduler = CommandScheduler.getInstance();
    for (int i = 0; i < cycles; i++) {
      SimHooks.stepTiming(DT);
      robot.step(DT);
      scheduler.run();
      cycle++;
      if (cycle % every == 0) {
        record(
            "cycle",
            list((double) cycle, robot.pose(), robot.command, feedforwards(robot.feedforwards)));
      }
    }
  }
}
