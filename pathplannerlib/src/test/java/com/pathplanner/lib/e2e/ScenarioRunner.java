package com.pathplanner.lib.e2e;

import static org.wpilib.units.Units.RotationsPerSecond;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.FollowPathCommand;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.commands.PathfindingCommand;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.controllers.PPLTVController;
import com.pathplanner.lib.controllers.PathFollowingController;
import com.pathplanner.lib.events.Event;
import com.pathplanner.lib.events.EventTrigger;
import com.pathplanner.lib.events.OneShotTriggerEvent;
import com.pathplanner.lib.events.PointTowardsZoneTrigger;
import com.pathplanner.lib.events.TriggerEvent;
import com.pathplanner.lib.path.ConstraintsZone;
import com.pathplanner.lib.path.EventMarker;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.IdealStartingState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPoint;
import com.pathplanner.lib.path.PointTowardsZone;
import com.pathplanner.lib.path.RotationTarget;
import com.pathplanner.lib.path.Waypoint;
import com.pathplanner.lib.pathfinding.LocalADStar;
import com.pathplanner.lib.pathfinding.Pathfinding;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import com.pathplanner.lib.trajectory.SwerveModuleTrajectoryState;
import com.pathplanner.lib.trajectory.TrajectoryAccess;
import com.pathplanner.lib.util.DriveFeedforwards;
import com.pathplanner.lib.util.FlippingUtil;
import com.pathplanner.lib.util.PPLibTelemetry;
import com.pathplanner.lib.util.PPLibTesting;
import com.pathplanner.lib.util.PathPlannerLogging;
import com.pathplanner.lib.util.swerve.SwerveSetpoint;
import com.pathplanner.lib.util.swerve.SwerveSetpointGenerator;
import java.io.File;
import java.lang.reflect.Constructor;
import java.lang.reflect.Executable;
import java.lang.reflect.InvocationTargetException;
import java.lang.reflect.Method;
import java.lang.reflect.Modifier;
import java.lang.reflect.ParameterizedType;
import java.lang.reflect.Type;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import org.json.simple.JSONArray;
import org.json.simple.JSONObject;
import org.mockito.MockedStatic;
import org.mockito.Mockito;
import org.mockito.invocation.InvocationOnMock;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.FunctionalCommand;
import org.wpilib.command2.InstantCommand;
import org.wpilib.command2.Subsystem;
import org.wpilib.command2.button.Trigger;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.event.EventLoop;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.networktables.DoubleArraySubscriber;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StructArraySubscriber;
import org.wpilib.networktables.StructSubscriber;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.tunable.Selectable;
import org.wpilib.util.Pair;
import org.wpilib.util.UsageReporting;

/**
 * Runs a scenario in the Java library and returns its trace, the same as the Python tests' runner
 * does in the Python library.
 *
 * <p>A scenario is a JSON file: the project whose src/main/deploy holds the files the library
 * reads, the robot, and the steps. Each step is an operation the runner performs; what it records
 * goes into the trace as [label, value] records, a value being a number, a string, a boolean, null
 * or a list of them. With "reports" true, the library's error, warning and usage reports are
 * recorded too.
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
      return list(p.getX(), p.getY(), radians(p.getRotation()));
    }
    if (v instanceof Translation2d t) {
      return list(t.getX(), t.getY());
    }
    if (v instanceof Rotation2d r) {
      return radians(r);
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
    if (v instanceof List<?> l && !l.isEmpty() && l.stream().allMatch(x -> x instanceof Event)) {
      return events(l);
    }
    if (v instanceof List<?> l) {
      return list(l.toArray());
    }
    if (v instanceof Optional<?> o) {
      return value(o.orElse(null));
    }
    if (v instanceof Enum<?> e) {
      return e.name();
    }
    return libraryValue(v);
  }

  /** The value recorded for one of the library's own types, the same as the Python runner's. */
  static Object libraryValue(Object v) {
    if (v instanceof PathPlannerTrajectoryState s) {
      JSONArray a = list("PathPlannerTrajectoryState");
      a.addAll((JSONArray) trajectoryState(s, true));
      return a;
    }
    if (v instanceof SwerveModuleTrajectoryState s) {
      return list(
          "SwerveModuleTrajectoryState",
          s.velocity,
          s.angle,
          TrajectoryAccess.fieldAngle(s),
          TrajectoryAccess.fieldPos(s),
          TrajectoryAccess.deltaPos(s));
    }
    if (v instanceof SwerveModuleVelocity s) {
      return list("SwerveModuleVelocity", s.velocity, s.angle);
    }
    if (v instanceof DriveFeedforwards ff) {
      return feedforwards(ff);
    }
    if (v instanceof PathPlannerTrajectory t) {
      return list("PathPlannerTrajectory", t.getTotalTimeSeconds(), (double) t.getStates().size());
    }
    if (v instanceof PathPlannerPath p) {
      return list("PathPlannerPath", (double) p.numPoints());
    }
    if (v instanceof PathPoint p) {
      return list(
          "PathPoint",
          p.position,
          p.distanceAlongPath,
          p.maxV,
          p.rotationTarget,
          p.constraints,
          p.waypointRelativePos);
    }
    if (v instanceof RotationTarget r) {
      return list("RotationTarget", r.position(), r.rotation());
    }
    if (v instanceof PathConstraints c) {
      return list(
          "PathConstraints",
          c.maxVelocityMPS(),
          c.maxAccelerationMPSSq(),
          c.maxAngularVelocityRadPerSec(),
          c.maxAngularAccelerationRadPerSecSq(),
          c.nominalVoltageVolts(),
          c.unlimited());
    }
    if (v instanceof GoalEndState g) {
      return list("GoalEndState", g.velocityMPS(), g.rotation());
    }
    if (v instanceof IdealStartingState g) {
      return list("IdealStartingState", g.velocityMPS(), g.rotation());
    }
    if (v instanceof ConstraintsZone z) {
      return list("ConstraintsZone", z.minPosition(), z.maxPosition(), z.constraints());
    }
    if (v instanceof PointTowardsZone z) {
      return list(
          "PointTowardsZone",
          z.name(),
          z.targetPosition(),
          z.rotationOffset(),
          z.minPosition(),
          z.maxPosition());
    }
    if (v instanceof EventMarker m) {
      return list("EventMarker", m.triggerName(), m.position(), m.endPosition(), m.command());
    }
    if (v instanceof LocalADStar.GridPosition g) {
      return list("GridPosition", g.x(), g.y());
    }
    if (v instanceof Waypoint w) {
      return list("Waypoint", w.prevControl(), w.anchor(), w.nextControl());
    }
    if (v instanceof OneShotTriggerEvent e) {
      return list("OneShotTriggerEvent", e.getTimestampSeconds(), e.getEventName());
    }
    if (v instanceof TriggerEvent e) {
      return list("TriggerEvent", e.getTimestampSeconds(), e.getEventName(), e.getValue());
    }
    if (v instanceof Event e) {
      return list(e.getClass().getSimpleName(), e.getTimestampSeconds());
    }
    if (v instanceof Command c) {
      return list("Command", c.getName());
    }
    return list("?", v.getClass().getSimpleName());
  }

  /**
   * A list of events: whether it is in time order, and its events in time order, those of equal
   * time by type and then by their record. Java orders a trajectory's events of equal time by its
   * PriorityQueue's heap, Python by a stable sort; both handle them in the same cycle.
   */
  @SuppressWarnings("unchecked")
  static Object events(List<?> l) {
    boolean ordered = true;
    for (int i = 1; i < l.size(); i++) {
      if (((Event) l.get(i - 1)).getTimestampSeconds() > ((Event) l.get(i)).getTimestampSeconds()) {
        ordered = false;
      }
    }
    List<JSONArray> recorded = new ArrayList<>();
    for (Object e : l) {
      recorded.add((JSONArray) value(e));
    }
    recorded.sort(
        Comparator.comparingDouble((JSONArray r) -> (Double) r.get(1))
            .thenComparing(r -> (String) r.get(0))
            .thenComparing(r -> r.toJSONString()));
    JSONArray out = list("events", ordered);
    out.add(recorded.stream().collect(java.util.stream.Collectors.toCollection(JSONArray::new)));
    return out;
  }

  /**
   * A rotation's radians, one within 1e-9 of -pi given as its value plus 2 pi, so that the same
   * rotation either side of the cut at pi, as the sign of a zero in atan2 decides, is recorded
   * alike. The same as the Python runner's.
   */
  static double radians(Rotation2d r) {
    double a = r.getRadians();
    return a < -Math.PI + 1e-9 ? a + 2 * Math.PI : a;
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

  /**
   * A state's public fields, and with full its protected ones too: its module states, none where it
   * has none, as Java's null and Python's empty list.
   */
  static Object trajectoryState(PathPlannerTrajectoryState s, boolean full) {
    JSONArray state =
        list(
            s.timeSeconds,
            s.pose,
            s.fieldSpeeds,
            s.linearVelocity,
            s.heading,
            feedforwards(s.feedforwards));
    if (full) {
      SwerveModuleTrajectoryState[] modules = TrajectoryAccess.moduleStates(s);
      state.addAll(
          list(
              TrajectoryAccess.deltaPos(s),
              TrajectoryAccess.deltaRot(s),
              modules == null || modules.length == 0 ? null : modules,
              TrajectoryAccess.constraints(s),
              TrajectoryAccess.waypointRelativePos(s)));
    }
    return state;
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
    // Pathfinding's pathfinder, which resetForTesting keeps, as the Python runner's reset clears it
    try {
      java.lang.reflect.Field f = Pathfinding.class.getDeclaredField("pathfinder");
      f.setAccessible(true);
      f.set(null, null);
      java.lang.reflect.Field comp = PPLibTelemetry.class.getDeclaredField("compMode");
      comp.setAccessible(true);
      comp.set(null, false);
      FlippingUtil.symmetryType = FlippingUtil.FieldSymmetry.kRotational;
      FlippingUtil.fieldSizeX = 16.54;
      FlippingUtil.fieldSizeY = 8.07;
      // The instance counts the usage reports carry, which each scenario starts from 0
      for (Class<?> c :
          List.of(PathPlannerPath.class, PathPlannerAuto.class, PathfindingCommand.class)) {
        java.lang.reflect.Field instances = c.getDeclaredField("instances");
        instances.setAccessible(true);
        instances.set(null, 0);
      }
    } catch (ReflectiveOperationException e) {
      throw new IllegalStateException(e);
    }
  }

  @SuppressWarnings("unchecked")
  private void record(String label, Object v) {
    JSONArray r = new JSONArray();
    r.add(label);
    r.add(value(v));
    trace.add(r);
  }

  /**
   * Sorts the reports recorded since mark by kind and then message, since a chooser builds its
   * autos in the order the files are listed, which is no set order.
   */
  @SuppressWarnings("unchecked")
  private void sortReports(int mark) {
    List<Object> reports = new ArrayList<>(trace.subList(mark, trace.size()));
    reports.sort(
        java.util.Comparator.comparing((Object r) -> (String) ((List<Object>) r).get(0))
            .thenComparing(r -> String.valueOf(((List<Object>) ((List<Object>) r).get(1)).get(0))));
    for (int i = 0; i < reports.size(); i++) {
      trace.set(mark + i, reports.get(i));
    }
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
    // With "reports", the error and warning reports made on this thread are recorded, and the
    // library's usage reports
    MockedStatic<DriverStationErrors> errors = null;
    if (Boolean.TRUE.equals(scenario.get("reports"))) {
      Thread thread = Thread.currentThread();
      UsageReporting.setReportUsageImpl(
          (resource, data) -> {
            if (Thread.currentThread() == thread && resource.startsWith("PathPlanner/")) {
              record("report.usage", List.of(resource, data));
            }
          });
      errors = Mockito.mockStatic(DriverStationErrors.class, this::reported);
    }
    try {
      for (Object s : (JSONArray) scenario.get("steps")) {
        JSONObject step = (JSONObject) s;
        perform((String) step.get("op"), step);
      }
    } finally {
      if (errors != null) {
        errors.close();
        UsageReporting.setReportUsageImpl(null);
      }
      resetLibrary();
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      SimHooks.resumeTiming();
      System.setProperty("user.dir", userDir);
    }
    return trace;
  }

  /**
   * Records an error or warning report: its message, with the deploy directory written as {@code
   * <deploy>}, and whether a stack trace goes with it.
   */
  private Object reported(InvocationOnMock invocation) {
    String kind = invocation.getMethod().getName().replace("report", "").toLowerCase();
    Object message =
        ((String) invocation.getArgument(0))
            .replace(new File(project, "src/main/deploy").getPath(), "<deploy>");
    Object second = invocation.getArgument(1);
    Object trace = second instanceof Boolean b ? b : second != null;
    record("report." + kind, List.of(message, trace));
    return null;
  }

  @SuppressWarnings("unchecked")
  private void perform(String op, JSONObject step) throws Exception {
    switch (op) {
      case "config" -> config(step);
      case "path" -> path(step);
      case "trajectory" -> trajectory(step);
      case "autoBuilder" -> autoBuilder(step);
      case "followPath" -> followPath(step);
      case "run" -> run(step);
      case "enabled" -> {
        DriverStationSim.setEnabled(Boolean.TRUE.equals(step.get("value")));
        DriverStationSim.notifyNewData();
      }
      case "eventLoop" -> objects.put((String) step.get("as"), new EventLoop());
      case "namedCommand" -> namedCommand(step);
      case "eventTrigger" -> eventTrigger(step);
      case "setpoint" -> setpoint(step);
      case "pathfinder" -> pathfinder(step);
      case "settle" -> settle(objects.get(step.getOrDefault("pathfinder", "pathfinder")));
      case "schedule" ->
          CommandScheduler.getInstance().schedule((Command) objects.get(step.get("command")));
      case "watch" -> {
        String label = (String) step.get("label");
        Trigger trigger = (Trigger) objects.get(step.get("trigger"));
        trigger.onTrue(new InstantCommand(() -> record(label, list((double) cycle, true))));
        trigger.onFalse(new InstantCommand(() -> record(label, list((double) cycle, false))));
      }
      case "pathInfo" -> {
        for (String method : PATH_GETTERS) {
          JSONObject c = new JSONObject();
          c.put("target", step.get("path"));
          c.put("method", method);
          call(c);
        }
      }
      case "override" -> override(step);
      case "configureCustom" -> {
        flip = Boolean.TRUE.equals(step.get("flip"));
        AutoBuilder.configureCustom(
            path -> new InstantCommand(() -> record("custom", path.name)),
            robot::pose,
            this::resetPose,
            () -> flip,
            Boolean.TRUE.equals(step.get("holonomic")));
      }
      case "chooser" -> chooser(step);
      case "equals" ->
          record(
              "equals",
              objects.get(step.get("a")).equals(arg(step.get("b"), Object.class, Object.class)));
      case "item" ->
          objects.put(
              (String) step.get("as"),
              ((List<?>) objects.get(step.get("list")))
                  .get(((Number) step.get("index")).intValue()));
      case "field" -> {
        Object target = objects.get(step.get("target"));
        Object v = fieldOf(target, (String) step.get("name"));
        if (step.containsKey("as")) {
          objects.put((String) step.get("as"), v);
        }
        if (Boolean.TRUE.equals(step.get("record"))) {
          record("field " + step.get("name"), v);
        }
      }
      case "setField" -> {
        // A static field of a class, or a field of a stored object
        Object target = step.containsKey("target") ? objects.get(step.get("target")) : null;
        Class<?> c = target != null ? target.getClass() : classFor((String) step.get("class"));
        java.lang.reflect.Field f = c.getField((String) step.get("field"));
        f.set(target, arg(step.get("value"), f.getType(), f.getGenericType()));
      }
      case "followPathAlone" -> followPathAlone(step);
      case "logging" -> logging(step);
      case "telemetry" -> telemetry();
      case "new" -> construct(step);
      case "call" -> call(step);
      case "command" -> {
        double[] c = numbers(step.get("speeds"));
        robot.output(new ChassisVelocities(c[0], c[1], c[2]), null);
      }
      case "scheduled" ->
          record("scheduled", ((Command) objects.get(step.get("command"))).isScheduled());
      default -> throw new IllegalArgumentException("Unknown op " + op);
    }
  }

  /**
   * Hands one of PPHolonomicDriveController's override methods a supplier of the step's constant: a
   * number, a pair of numbers for both axes, or a rotation's radians or null.
   */
  @SuppressWarnings("deprecation")
  private static void override(JSONObject step) {
    String method = (String) step.get("method");
    Object v = step.get("value");
    if (method.equals("setRotationTargetOverride")) {
      Optional<Rotation2d> target =
          v == null ? Optional.empty() : Optional.of(new Rotation2d(((Number) v).doubleValue()));
      PPHolonomicDriveController.setRotationTargetOverride(() -> target);
      return;
    }
    if (v instanceof JSONArray pair) {
      double x = ((Number) pair.get(0)).doubleValue();
      double y = ((Number) pair.get(1)).doubleValue();
      PPHolonomicDriveController.overrideXYFeedback(() -> x, () -> y);
      return;
    }
    double d = ((Number) v).doubleValue();
    switch (method) {
      case "overrideXFeedback" -> PPHolonomicDriveController.overrideXFeedback(() -> d);
      case "overrideYFeedback" -> PPHolonomicDriveController.overrideYFeedback(() -> d);
      case "overrideRotationFeedback" ->
          PPHolonomicDriveController.overrideRotationFeedback(() -> d);
      default -> throw new IllegalArgumentException("No override " + method);
    }
  }

  /**
   * Records the auto chooser's options and their commands, sorted since the files are listed in no
   * set order, and the command it selects, with the project's auto names, also sorted.
   */
  @SuppressWarnings("unchecked")
  private void chooser(JSONObject step) throws ReflectiveOperationException {
    // With no default given, the builders' own default
    String defaultName = (String) step.get("default");
    JSONArray keep = (JSONArray) step.get("keep");
    java.util.function.Function<
            java.util.stream.Stream<PathPlannerAuto>, java.util.stream.Stream<PathPlannerAuto>>
        modifier = autos -> autos.filter(a -> keep.contains(a.getName()));
    Selectable<Command> chooser;
    int mark = trace.size();
    try {
      if (keep == null) {
        chooser =
            defaultName == null
                ? AutoBuilder.buildAutoChooser()
                : AutoBuilder.buildAutoChooser(defaultName);
      } else {
        chooser =
            defaultName == null
                ? AutoBuilder.buildAutoChooserWithOptionsModifier(modifier)
                : AutoBuilder.buildAutoChooserWithOptionsModifier(defaultName, modifier);
      }
    } catch (RuntimeException e) {
      sortReports(mark);
      record("chooser", list("error", e.getMessage()));
      return;
    }
    sortReports(mark);
    java.lang.reflect.Field map = Selectable.class.getDeclaredField("m_map");
    map.setAccessible(true);
    Map<String, Command> commands = (Map<String, Command>) map.get(chooser);
    List<String> names = new ArrayList<>(commands.keySet());
    names.sort(null);
    List<Object> options = new ArrayList<>();
    for (String name : names) {
      options.add(list(name, commands.get(name)));
    }
    List<String> autoNames = new ArrayList<>(AutoBuilder.getAllAutoNames());
    autoNames.sort(null);
    record("chooser", list(autoNames, options, chooser.getSelected()));
  }

  /**
   * Schedules a FollowPathCommand with no requirements and its own holonomic controller, so it runs
   * beside another, its output recorded rather than driven.
   */
  private void followPathAlone(JSONObject step) {
    PPHolonomicDriveController controller =
        holonomicController((JSONObject) step.get("controller"));
    String label = (String) step.getOrDefault("label", "alone");
    Command command =
        new FollowPathCommand(
            (PathPlannerPath) objects.get(step.get("path")),
            robot::pose,
            robot::robotRelativeSpeeds,
            (speeds, ff) -> record(label, list((double) cycle, speeds)),
            controller,
            config,
            () -> flip);
    objects.put((String) step.getOrDefault("as", "alone"), command);
    CommandScheduler.getInstance().schedule(command);
  }

  /** Records what PathPlannerLogging logs, for the callbacks the step names; the rest off. */
  private void logging(JSONObject step) {
    JSONArray names = (JSONArray) step.getOrDefault("log", new JSONArray());
    PathPlannerLogging.setLogCurrentPoseCallback(
        names.contains("currentPose")
            ? v -> record("log.currentPose", list((double) cycle, v))
            : null);
    PathPlannerLogging.setLogTargetPoseCallback(
        names.contains("targetPose")
            ? v -> record("log.targetPose", list((double) cycle, v))
            : null);
    PathPlannerLogging.setLogActivePathCallback(
        names.contains("activePath")
            ? v -> record("log.activePath", list((double) cycle, v))
            : null);
  }

  /** Records the values PPLibTelemetry last published, read by new subscribers. */
  private void telemetry() {
    NetworkTableInstance nt = NetworkTableInstance.getDefault();
    try (DoubleArraySubscriber vel =
            nt.getDoubleArrayTopic("/PathPlanner/vel").subscribe(new double[0]);
        StructSubscriber<Pose2d> pose =
            nt.getStructTopic("/PathPlanner/currentPose", Pose2d.struct).subscribe(new Pose2d());
        StructSubscriber<Pose2d> target =
            nt.getStructTopic("/PathPlanner/targetPose", Pose2d.struct).subscribe(new Pose2d());
        StructArraySubscriber<Pose2d> path =
            nt.getStructArrayTopic("/PathPlanner/activePath", Pose2d.struct)
                .subscribe(new Pose2d[0])) {
      record("telemetry", list(vel.get(), pose.get(), target.get(), path.get()));
    }
  }

  /** The getters pathInfo records, the same as the Python runner's. */
  private static final String[] PATH_GETTERS = {
    "getStartingHolonomicPose",
    "getStartingDifferentialPose",
    "getInitialHeading",
    "isReversed",
    "isChoreoPath",
    "numPoints",
    "getGlobalConstraints",
    "getGoalEndState",
    "getIdealStartingState",
    "getEventMarkers",
    "getWaypoints",
    "getRotationTargets",
    "getPointTowardsZones",
    "getConstraintZones",
    "getAllPathPoints",
    "getPathPoses"
  };

  private static final String[] PACKAGES = {
    "auto",
    "commands",
    "config",
    "controllers",
    "events",
    "path",
    "pathfinding",
    "trajectory",
    "util",
    "util.swerve"
  };

  /** The library's class of a scenario's name for it. */
  static Class<?> classFor(String name) {
    for (String pkg : PACKAGES) {
      try {
        return Class.forName("com.pathplanner.lib." + pkg + "." + name);
      } catch (ClassNotFoundException e) {
        // Try the next package.
      }
    }
    if (name.equals("FieldSymmetry")) {
      // A module's class in Python, FlippingUtil's own in Java
      return FlippingUtil.FieldSymmetry.class;
    }
    if (name.equals("GridPosition")) {
      // A module's class in Python, LocalADStar's own in Java
      return LocalADStar.GridPosition.class;
    }
    throw new IllegalArgumentException("No class " + name);
  }

  /** A JSON argument that does not convert to a parameter's type. */
  private static class NoConversion extends Exception {}

  /** A call's argument from its JSON and the parameter's type, the same as the Python runner's. */
  private Object arg(Object a, Class<?> type, Type generic) throws NoConversion {
    if (a == null) {
      if (type.isPrimitive()) {
        throw new NoConversion();
      }
      return null;
    }
    if (a instanceof Number n) {
      if (type == double.class || type == Double.class || type == Object.class) {
        return n.doubleValue();
      }
      if (type == int.class || type == Integer.class) {
        return n.intValue();
      }
      if (type == long.class || type == Long.class) {
        return n.longValue();
      }
      throw new NoConversion();
    }
    if (a instanceof Boolean b) {
      if (type == boolean.class || type == Boolean.class || type == Object.class) {
        return b;
      }
      throw new NoConversion();
    }
    if (a instanceof String str) {
      if (type == String.class || type == Object.class) {
        return str;
      }
      throw new NoConversion();
    }
    if (a instanceof JSONArray array) {
      return sequence(array, type, generic);
    }
    JSONObject o = (JSONObject) a;
    String kind = (String) o.keySet().iterator().next();
    Object v = o.get(kind);
    Object result =
        switch (kind) {
          case "ref" -> objects.get(v);
          case "pose" -> {
            double[] d = numbers(v);
            yield new Pose2d(d[0], d[1], new Rotation2d(d[2]));
          }
          case "translation" -> {
            double[] d = numbers(v);
            yield new Translation2d(d[0], d[1]);
          }
          case "pair" -> {
            JSONArray p = (JSONArray) v;
            double[] p0 = numbers(p.get(0));
            double[] p1 = numbers(p.get(1));
            yield Pair.of(new Translation2d(p0[0], p0[1]), new Translation2d(p1[0], p1[1]));
          }
          case "rotation" -> new Rotation2d(((Number) v).doubleValue());
          case "speeds" -> {
            double[] d = numbers(v);
            yield new ChassisVelocities(d[0], d[1], d[2]);
          }
          case "list" -> sequence((JSONArray) v, type, generic);
          case "constraints" -> {
            JSONArray c = (JSONArray) v;
            yield new PathConstraints(
                ((Number) c.get(0)).doubleValue(),
                ((Number) c.get(1)).doubleValue(),
                ((Number) c.get(2)).doubleValue(),
                ((Number) c.get(3)).doubleValue(),
                ((Number) c.get(4)).doubleValue(),
                (Boolean) c.get(5));
          }
          case "goal" -> {
            double[] d = numbers(v);
            yield new GoalEndState(d[0], new Rotation2d(d[1]));
          }
          case "ideal" -> {
            double[] d = numbers(v);
            yield new IdealStartingState(d[0], new Rotation2d(d[1]));
          }
          case "moduleVelocity" -> {
            double[] d = numbers(v);
            yield new SwerveModuleVelocity(d[0], new Rotation2d(d[1]));
          }
          case "int" -> {
            if (type != int.class && type != Integer.class) {
              throw new NoConversion();
            }
            yield ((Number) v).intValue();
          }
          case "enum" -> {
            JSONArray e = (JSONArray) v;
            yield enumValue(classFor((String) e.get(0)), (String) e.get(1));
          }
          default -> throw new IllegalArgumentException("No argument of kind " + kind);
        };
    if (result != null && !box(type).isInstance(result)) {
      throw new NoConversion();
    }
    return result;
  }

  @SuppressWarnings({"unchecked", "rawtypes"})
  private static Object enumValue(Class<?> c, String name) {
    return Enum.valueOf((Class<? extends Enum>) c, name);
  }

  private static Class<?> box(Class<?> type) {
    if (type == double.class) {
      return Double.class;
    }
    if (type == int.class) {
      return Integer.class;
    }
    if (type == boolean.class) {
      return Boolean.class;
    }
    if (type == long.class) {
      return Long.class;
    }
    return type;
  }

  private Object sequence(JSONArray array, Class<?> type, Type generic) throws NoConversion {
    if (type.isArray()) {
      Class<?> element = type.getComponentType();
      Object out = java.lang.reflect.Array.newInstance(element, array.size());
      for (int i = 0; i < array.size(); i++) {
        java.lang.reflect.Array.set(out, i, arg(array.get(i), element, element));
      }
      return out;
    }
    if (!List.class.isAssignableFrom(type) && type != Object.class) {
      throw new NoConversion();
    }
    Class<?> element = Object.class;
    if (generic instanceof ParameterizedType pt
        && pt.getActualTypeArguments()[0] instanceof Class<?> c) {
      element = c;
    }
    List<Object> out = new ArrayList<>();
    for (Object x : array) {
      out.add(arg(x, element, element));
    }
    return out;
  }

  private Object[] args(Executable e, JSONArray json) throws NoConversion {
    Class<?>[] types = e.getParameterTypes();
    Type[] generics = e.getGenericParameterTypes();
    if (types.length != json.size()) {
      throw new NoConversion();
    }
    Object[] out = new Object[types.length];
    for (int i = 0; i < types.length; i++) {
      out[i] = arg(json.get(i), types[i], generics[i]);
    }
    return out;
  }

  /** A call that may throw, recorded as an error if it does. */
  private interface Call {
    Object call() throws Exception;
  }

  private void storeAndRecord(JSONObject step, String label, Call call) throws Exception {
    Object result;
    try {
      result = call.call();
    } catch (InvocationTargetException e) {
      // The library's message too, where the step asks
      if (Boolean.TRUE.equals(step.get("message"))) {
        record(label, list("error", e.getCause().getMessage()));
      } else {
        record(label, list("error"));
      }
      return;
    }
    if (step.containsKey("as")) {
      objects.put(
          (String) step.get("as"), result instanceof Optional<?> o ? o.orElse(null) : result);
    }
    if (!Boolean.FALSE.equals(step.get("record"))) {
      record(label, result);
    }
  }

  private void construct(JSONObject step) throws Exception {
    Class<?> c = classFor((String) step.get("class"));
    JSONArray json = (JSONArray) step.getOrDefault("args", new JSONArray());
    for (Constructor<?> k : c.getConstructors()) {
      Object[] a;
      try {
        a = args(k, json);
      } catch (NoConversion e) {
        continue;
      }
      storeAndRecord(step, "new " + step.get("class"), () -> k.newInstance(a));
      return;
    }
    throw new IllegalArgumentException("No constructor of " + c.getName() + " takes " + json);
  }

  private void call(JSONObject step) throws Exception {
    Object target = step.containsKey("target") ? objects.get(step.get("target")) : null;
    if (step.containsKey("target") && target == null) {
      throw new IllegalStateException("No object named " + step.get("target"));
    }
    Class<?> c = target != null ? target.getClass() : classFor((String) step.get("class"));
    String name = (String) step.getOrDefault("java", step.get("method"));
    JSONArray json = (JSONArray) step.getOrDefault("args", new JSONArray());
    // The public methods, then the class's own, so that a protected one the Python library has as
    // public, such as EventScheduler's scheduleCommand, can be called too
    List<Method> methods = new ArrayList<>(List.of(c.getMethods()));
    methods.addAll(List.of(c.getDeclaredMethods()));
    for (Method m : methods) {
      if (!m.getName().equals(name) || (target == null && !Modifier.isStatic(m.getModifiers()))) {
        continue;
      }
      Object[] a;
      try {
        a = args(m, json);
      } catch (NoConversion e) {
        continue;
      }
      m.setAccessible(true);
      storeAndRecord(step, "call " + step.get("method"), () -> m.invoke(target, a));
      return;
    }
    throw new IllegalArgumentException(
        "No method " + name + " of " + c.getName() + " takes " + json);
  }

  private void config(JSONObject step) throws Exception {
    RobotConfig c;
    try {
      c = RobotConfig.fromGUISettings();
    } catch (IllegalArgumentException e) {
      // The library's message too, where the step asks
      record(
          "config",
          Boolean.TRUE.equals(step.get("message")) ? list("error", e.getMessage()) : list("error"));
      return;
    }
    config = c;
    objects.put("config", c);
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
  private void path(JSONObject step) {
    String name = (String) step.get("name");
    PathPlannerPath path;
    try {
      if (Boolean.TRUE.equals(step.get("choreo"))) {
        path =
            step.containsKey("split")
                ? PathPlannerPath.fromChoreoTrajectory(
                    name, ((Number) step.get("split")).intValue())
                : PathPlannerPath.fromChoreoTrajectory(name);
      } else {
        path = PathPlannerPath.fromPathFile(name);
      }
    } catch (Exception e) {
      record("path.points", list("error"));
      return;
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
    boolean full = Boolean.TRUE.equals(step.get("full"));
    JSONArray states = new JSONArray();
    for (PathPlannerTrajectoryState s : t.getStates()) {
      states.add(trajectoryState(s, full));
    }
    record("trajectory.states", states);
  }

  /**
   * Runs the swerve setpoint generator from rest through the commanded robot-relative speeds, each
   * [vx, vy, omega, seconds], recording each setpoint.
   */
  private void setpoint(JSONObject step) throws Exception {
    double maxSteer = ((Number) step.get("maxSteer")).doubleValue();
    SwerveSetpointGenerator generator =
        Boolean.TRUE.equals(step.get("rotations"))
            ? new SwerveSetpointGenerator(config, RotationsPerSecond.of(maxSteer))
            : new SwerveSetpointGenerator(config, maxSteer);
    int n = config.numModules;
    SwerveModuleVelocity[] modules = new SwerveModuleVelocity[n];
    // From rest, or from the given module velocities, each [velocity, angle]
    JSONArray start = (JSONArray) step.get("startModules");
    for (int m = 0; m < n; m++) {
      if (start == null) {
        modules[m] = new SwerveModuleVelocity();
      } else {
        double[] v = numbers(start.get(m));
        modules[m] = new SwerveModuleVelocity(v[0], new Rotation2d(v[1]));
      }
    }
    SwerveSetpoint setpoint =
        new SwerveSetpoint(config.toChassisSpeeds(modules), modules, DriveFeedforwards.zeros(n));
    Object voltage = step.get("voltage");
    PathConstraints constraints = null;
    if (step.containsKey("constraints")) {
      JSONObject c = new JSONObject();
      c.put("constraints", step.get("constraints"));
      constraints = (PathConstraints) arg(c, PathConstraints.class, PathConstraints.class);
    }
    int every = (int) number(step, "every", 1.0);
    int count = 0;
    for (Object o : (JSONArray) step.get("commands")) {
      double[] c = numbers(o);
      ChassisVelocities desired = new ChassisVelocities(c[0], c[1], c[2]);
      for (int i = 0; i < (int) Math.round(c[3] / DT); i++) {
        if (voltage == null) {
          setpoint =
              constraints == null
                  ? generator.generateSetpoint(setpoint, desired, DT)
                  : generator.generateSetpoint(setpoint, desired, constraints, DT);
        } else {
          double v = "NaN".equals(voltage) ? Double.NaN : ((Number) voltage).doubleValue();
          setpoint = generator.generateSetpoint(setpoint, desired, constraints, DT, v);
        }
        count++;
        if (count % every == 0) {
          record(
              "setpoint",
              list(
                  setpoint.robotRelativeSpeeds(),
                  list((Object[]) setpoint.moduleStates()),
                  feedforwards(setpoint.feedforwards())));
        }
      }
    }
  }

  /** Makes a LocalADStar from the project's navgrid.json, as Pathfinding's pathfinder. */
  private void pathfinder(JSONObject step) {
    LocalADStar pathfinder = new LocalADStar();
    Pathfinding.setPathfinder(pathfinder);
    objects.put((String) step.getOrDefault("as", "pathfinder"), pathfinder);
  }

  /**
   * Waits for the pathfinder's last plan: until it has taken every request and then slept, so that
   * the plan a scenario reads is its final one, whatever the thread's timing. The same as the
   * Python runner's.
   */
  static void settle(Object pathfinder) throws Exception {
    Class<?> c = LocalADStar.class;
    java.lang.reflect.Field reset = c.getDeclaredField("requestReset");
    java.lang.reflect.Field minor = c.getDeclaredField("requestMinor");
    java.lang.reflect.Field major = c.getDeclaredField("requestMajor");
    java.lang.reflect.Field thread = c.getDeclaredField("planningThread");
    for (var f : new java.lang.reflect.Field[] {reset, minor, major, thread}) {
      f.setAccessible(true);
    }
    Thread planner = (Thread) thread.get(pathfinder);
    long deadline = System.nanoTime() + 20_000_000_000L;
    while (System.nanoTime() < deadline) {
      boolean busy =
          reset.getBoolean(pathfinder)
              || minor.getBoolean(pathfinder)
              || major.getBoolean(pathfinder);
      if (!busy && planner.getState() == Thread.State.TIMED_WAITING) {
        return;
      }
      Thread.sleep(1);
    }
    StringBuilder state = new StringBuilder("The pathfinder did not settle:");
    for (String name :
        new String[] {
          "requestReset", "requestMinor", "requestMajor", "requestStart", "requestGoal", "eps"
        }) {
      java.lang.reflect.Field f = c.getDeclaredField(name);
      f.setAccessible(true);
      state.append(' ').append(name).append(' ').append(f.get(pathfinder));
    }
    throw new IllegalStateException(state.toString());
  }

  /** A field of an object by its name, public or not, as the Python runner's getattr reads one. */
  private static Object fieldOf(Object target, String name) throws ReflectiveOperationException {
    try {
      return target.getClass().getField(name).get(target);
    } catch (NoSuchFieldException e) {
      java.lang.reflect.Field f = target.getClass().getDeclaredField(name);
      f.setAccessible(true);
      return f.get(target);
    }
  }

  /** Pathfinding's pathfinder, or null. */
  private static Object currentPathfinder() throws Exception {
    java.lang.reflect.Field f = Pathfinding.class.getDeclaredField("pathfinder");
    f.setAccessible(true);
    return f.get(null);
  }

  /** Records a pose reset, and resets the robot unless the pose is null. */
  private void resetPose(Pose2d pose) {
    record("resetPose", list((double) cycle, pose));
    if (pose != null) {
      robot.resetPose(pose);
    }
  }

  /** Records when an EventTrigger, or a PointTowardsZoneTrigger if zone, turns on and off. */
  private void eventTrigger(JSONObject step) {
    String name = (String) step.get("name");
    boolean zone = Boolean.TRUE.equals(step.get("zone"));
    String label = (zone ? "zone " : "trigger ") + name;
    Trigger trigger = zone ? new PointTowardsZoneTrigger(name) : new EventTrigger(name);
    trigger.onTrue(new InstantCommand(() -> record(label, list((double) cycle, true))));
    trigger.onFalse(new InstantCommand(() -> record(label, list((double) cycle, false))));
  }

  /** Registers a named command that records when it starts and ends, and runs for seconds. */
  private void namedCommand(JSONObject step) {
    String name = (String) step.get("name");
    int cycles = (int) Math.round(number(step, "seconds", 0.0) / DT);
    int[] started = {0};
    // Its executes counted and recorded at its end, where the step asks
    int[] executes = {0};
    boolean count = Boolean.TRUE.equals(step.get("executes"));
    JSONArray requires = (JSONArray) step.getOrDefault("requires", new JSONArray());
    Subsystem[] requirements = new Subsystem[requires.size()];
    for (int i = 0; i < requirements.length; i++) {
      requirements[i] = subsystem((String) requires.get(i));
    }
    Command command =
        new FunctionalCommand(
            () -> {
              started[0] = cycle;
              record("start " + name, (double) cycle);
            },
            () -> executes[0]++,
            interrupted ->
                record(
                    "end " + name,
                    count
                        ? list((double) cycle, interrupted, (double) executes[0])
                        : list((double) cycle, interrupted)),
            () -> cycle - started[0] >= cycles,
            requirements);
    NamedCommands.registerCommand(name, command);
  }

  /** The scenario's subsystem of that name, made the first time it is named. */
  private Subsystem subsystem(String name) {
    return (Subsystem) objects.computeIfAbsent(name, n -> new Subsystem() {});
  }

  /**
   * A holonomic controller of the translation and rotation gains, each [kP, kI, kD] and an i-zone
   * after them if given, and the period if given.
   */
  private static PPHolonomicDriveController holonomicController(JSONObject spec) {
    PIDConstants t = pid(numbers(spec.get("translation")));
    PIDConstants r = pid(numbers(spec.get("rotation")));
    return spec.containsKey("period")
        ? new PPHolonomicDriveController(t, r, number(spec, "period", DT))
        : new PPHolonomicDriveController(t, r);
  }

  private static PIDConstants pid(double[] k) {
    return k.length > 3
        ? new PIDConstants(k[0], k[1], k[2], k[3])
        : new PIDConstants(k[0], k[1], k[2]);
  }

  private void autoBuilder(JSONObject step) {
    JSONObject spec = (JSONObject) step.get("controller");
    PathFollowingController controller;
    if (spec.get("type").equals("holonomic")) {
      controller = holonomicController(spec);
    } else {
      controller = new PPLTVController(DT);
    }
    objects.put("controller", controller);
    flip = Boolean.TRUE.equals(step.get("flip"));
    Subsystem drive = new Subsystem() {};
    objects.put("drive", drive);
    AutoBuilder.configure(
        robot::pose,
        this::resetPose,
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

  private void run(JSONObject step) throws Exception {
    int every = (int) number(step, "every", 1);
    int cycles = (int) Math.round(((Number) step.get("seconds")).doubleValue() / DT);
    CommandScheduler scheduler = CommandScheduler.getInstance();
    for (int i = 0; i < cycles; i++) {
      SimHooks.stepTiming(DT);
      robot.step(DT);
      if (Boolean.TRUE.equals(step.get("settle")) && currentPathfinder() != null) {
        settle(currentPathfinder());
      }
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
