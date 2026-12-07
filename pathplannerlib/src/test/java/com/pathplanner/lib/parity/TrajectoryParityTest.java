package com.pathplanner.lib.parity;

import static org.junit.jupiter.api.Assertions.assertEquals;

import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import java.io.File;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import org.json.simple.JSONArray;
import org.json.simple.JSONObject;
import org.json.simple.parser.JSONParser;
import org.junit.jupiter.api.Test;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.system.DCMotor;

/**
 * Holds the Java library's trajectories for the example project's paths to the fixture the Python
 * library's parity test compares its own against. With PARITY_WRITE set, it writes the fixture
 * instead. The fixture also holds the drive motor this WPILib gives for the project's motor type,
 * so the Python test builds the same one whatever its own WPILib gives.
 */
public class TrajectoryParityTest {
  private static final List<String> PATHS = List.of("Pickup", "Score");
  // Gradle runs the tests from its install folder, so the paths start at the repository's root.
  private static final File ROOT = repositoryRoot();
  private static final File PROJECT = new File(ROOT, "examples/java");
  private static final Path FIXTURE =
      ROOT.toPath().resolve("pathplannerlib-python/tests/parity/java_trajectories.json");
  private static final double TOLERANCE = 1e-9;

  private static File repositoryRoot() {
    File dir = new File(System.getProperty("user.dir")).getAbsoluteFile();
    while (dir != null && !new File(dir, "examples/java/src/main/deploy").isDirectory()) {
      dir = dir.getParentFile();
    }
    if (dir == null) {
      throw new IllegalStateException("No examples/java above " + System.getProperty("user.dir"));
    }
    return dir;
  }

  @SuppressWarnings("unchecked")
  private static JSONArray numbers(double... values) {
    JSONArray array = new JSONArray();
    for (double v : values) {
      array.add(v);
    }
    return array;
  }

  @SuppressWarnings("unchecked")
  private static JSONObject state(PathPlannerTrajectoryState s) {
    JSONObject o = new JSONObject();
    o.put("time", s.timeSeconds);
    o.put("pose", numbers(s.pose.getX(), s.pose.getY(), s.pose.getRotation().getRadians()));
    o.put("fieldSpeeds", numbers(s.fieldSpeeds.vx, s.fieldSpeeds.vy, s.fieldSpeeds.omega));
    o.put("linearVelocity", s.linearVelocity);
    o.put("heading", s.heading.getRadians());
    o.put("accelerations", numbers(s.feedforwards.accelerationsMPSSq()));
    o.put("forces", numbers(s.feedforwards.linearForcesNewtons()));
    o.put("torqueCurrents", numbers(s.feedforwards.torqueCurrentsAmps()));
    o.put("robotRelativeForcesX", numbers(s.feedforwards.robotRelativeForcesXNewtons()));
    o.put("robotRelativeForcesY", numbers(s.feedforwards.robotRelativeForcesYNewtons()));
    return o;
  }

  @SuppressWarnings("unchecked")
  private static JSONObject generate() throws Exception {
    // WPILib's simulated deploy directory is user.dir's src/main/deploy.
    String userDir = System.getProperty("user.dir");
    System.setProperty("user.dir", PROJECT.getPath());
    try {
      RobotConfig config = RobotConfig.fromGUISettings();
      JSONObject settings =
          (JSONObject)
              new JSONParser()
                  .parse(
                      Files.readString(
                          PROJECT.toPath().resolve("src/main/deploy/pathplanner/settings.json")));
      String motorType = (String) settings.get("driveMotorType");
      if (!motorType.equals("krakenX60")) {
        throw new IllegalStateException("The parity test knows only krakenX60, not " + motorType);
      }
      DCMotor motor = DCMotor.getKrakenX60(1);
      JSONObject motorJson = new JSONObject();
      motorJson.put("type", motorType);
      motorJson.put(
          "constants",
          numbers(
              motor.nominalVoltage,
              motor.stallTorque,
              motor.stallCurrent,
              motor.freeCurrent,
              motor.freeSpeed));
      JSONObject paths = new JSONObject();
      for (String name : PATHS) {
        PathPlannerPath path = PathPlannerPath.fromPathFile(name);
        PathPlannerTrajectory trajectory =
            path.generateTrajectory(
                new ChassisVelocities(), path.getIdealStartingState().rotation(), config);
        JSONArray states = new JSONArray();
        for (PathPlannerTrajectoryState s : trajectory.getStates()) {
          states.add(state(s));
        }
        paths.put(name, states);
      }
      JSONObject fixture = new JSONObject();
      fixture.put("motor", motorJson);
      fixture.put("paths", paths);
      return fixture;
    } finally {
      System.setProperty("user.dir", userDir);
      PathPlannerPath.clearCache();
    }
  }

  private static void assertSame(String where, Object expected, Object actual) {
    if (expected instanceof JSONArray e) {
      JSONArray a = (JSONArray) actual;
      assertEquals(e.size(), a.size(), where + " length");
      for (int i = 0; i < e.size(); i++) {
        assertSame(where + "[" + i + "]", e.get(i), a.get(i));
      }
    } else if (expected instanceof JSONObject e) {
      JSONObject a = (JSONObject) actual;
      assertEquals(e.keySet(), a.keySet(), where + " keys");
      for (Object key : e.keySet()) {
        assertSame(where + "." + key, e.get(key), a.get(key));
      }
    } else if (expected instanceof String e) {
      assertEquals(e, actual, where);
    } else {
      assertEquals(
          ((Number) expected).doubleValue(), ((Number) actual).doubleValue(), TOLERANCE, where);
    }
  }

  @Test
  public void javaTrajectoriesMatchTheFixture() throws Exception {
    JSONObject generated = generate();
    if (System.getenv("PARITY_WRITE") != null) {
      Files.createDirectories(FIXTURE.getParent());
      Files.writeString(FIXTURE, generated.toJSONString() + "\n");
      return;
    }
    Object fixture = new JSONParser().parse(Files.readString(FIXTURE));
    assertSame("fixture", fixture, generated);
  }
}
