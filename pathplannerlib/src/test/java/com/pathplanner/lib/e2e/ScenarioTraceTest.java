package com.pathplanner.lib.e2e;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.File;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.TreeSet;
import java.util.stream.Stream;
import org.json.simple.JSONArray;
import org.json.simple.JSONObject;
import org.json.simple.parser.JSONParser;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.MethodSource;
import org.wpilib.math.system.DCMotor;

/**
 * Runs each scenario the Python library's end-to-end tests share in the Java library, and holds its
 * trace to the committed one, which the Python tests compare their own against. With PARITY_WRITE
 * set, it writes the traces instead. It also holds motors.json, the drive motors this WPILib gives,
 * so the Python tests build the same ones whatever their own WPILib gives.
 */
public class ScenarioTraceTest {
  private static final double TOLERANCE = 1e-9;
  // Gradle runs the tests from its install folder, so the paths start at the repository's root.
  static final File ROOT = repositoryRoot();
  private static final Path E2E = ROOT.toPath().resolve("pathplannerlib-python/tests/e2e");

  private static File repositoryRoot() {
    File dir = new File(System.getProperty("user.dir")).getAbsoluteFile();
    while (dir != null && !new File(dir, "pathplannerlib-python/tests/e2e").isDirectory()) {
      dir = dir.getParentFile();
    }
    if (dir == null) {
      throw new IllegalStateException(
          "No pathplannerlib-python above " + System.getProperty("user.dir"));
    }
    return dir;
  }

  static Stream<String> scenarios() throws Exception {
    List<String> names = new ArrayList<>();
    try (var files = Files.list(E2E.resolve("scenarios"))) {
      files
          .map(p -> p.getFileName().toString())
          .filter(n -> n.endsWith(".json"))
          .sorted()
          .forEach(n -> names.add(n.substring(0, n.length() - 5)));
    }
    return names.stream();
  }

  private static void hold(Path file, Object generated) throws Exception {
    if (System.getenv("PARITY_WRITE") != null) {
      Files.createDirectories(file.getParent());
      Files.writeString(file, toJson(generated) + "\n");
      return;
    }
    Object committed = new JSONParser().parse(Files.readString(file));
    assertSame(file.getFileName().toString(), committed, generated);
  }

  /** JSON, with Infinity and NaN written as Python's json module writes and reads them. */
  private static String toJson(Object o) {
    if (o == null) {
      return "null";
    }
    if (o instanceof Boolean b) {
      return b.toString();
    }
    if (o instanceof String str) {
      return "\"" + JSONObject.escape(str) + "\"";
    }
    if (o instanceof Number n) {
      double d = n.doubleValue();
      if (Double.isNaN(d)) {
        return "NaN";
      }
      if (Double.isInfinite(d)) {
        return d > 0 ? "Infinity" : "-Infinity";
      }
      return Double.toString(d);
    }
    if (o instanceof JSONArray a) {
      StringBuilder b = new StringBuilder("[");
      for (int i = 0; i < a.size(); i++) {
        b.append(i > 0 ? "," : "").append(toJson(a.get(i)));
      }
      return b.append("]").toString();
    }
    JSONObject m = (JSONObject) o;
    StringBuilder b = new StringBuilder("{");
    boolean first = true;
    for (Object key : new TreeSet<Object>(m.keySet())) {
      b.append(first ? "" : ",").append(toJson(key)).append(":").append(toJson(m.get(key)));
      first = false;
    }
    return b.append("}").toString();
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
    } else if (expected instanceof Number e && actual instanceof Number a) {
      assertEquals(e.doubleValue(), a.doubleValue(), TOLERANCE, where);
    } else {
      assertEquals(expected, actual, where);
    }
  }

  @ParameterizedTest
  @MethodSource("scenarios")
  void scenarioMatchesItsTrace(String name) throws Exception {
    JSONObject scenario =
        (JSONObject)
            new JSONParser().parse(Files.readString(E2E.resolve("scenarios/" + name + ".json")));
    JSONArray trace = new ScenarioRunner(scenario, ROOT).run();
    hold(E2E.resolve("traces/" + name + ".json"), trace);
  }

  @Test
  @SuppressWarnings("unchecked")
  void motorsMatchTheirFile() throws Exception {
    JSONObject motors = new JSONObject();
    String[] names = {
      "krakenX60", "krakenX60FOC", "falcon500", "falcon500FOC", "vortex", "NEO", "CIM", "miniCIM"
    };
    DCMotor[] built = {
      DCMotor.getKrakenX60(1),
      DCMotor.getKrakenX60Foc(1),
      DCMotor.getFalcon500(1),
      DCMotor.getFalcon500Foc(1),
      DCMotor.getNeoVortex(1),
      DCMotor.getNEO(1),
      DCMotor.getCIM(1),
      DCMotor.getMiniCIM(1)
    };
    for (int i = 0; i < names.length; i++) {
      DCMotor m = built[i];
      motors.put(
          names[i],
          ScenarioRunner.list(
              m.nominalVoltage, m.stallTorque, m.stallCurrent, m.freeCurrent, m.freeSpeed));
    }
    hold(E2E.resolve("traces/motors.json"), motors);
  }
}
