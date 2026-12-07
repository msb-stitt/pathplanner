# PathPlannerLib-Python

Main repo: https://github.com/mjansen4857/pathplanner

## Testing against the Java library

This fork holds the Python library to the Java library. Each scenario in `tests/e2e/scenarios`
runs in both libraries on a first-order model robot, `tests/e2e/robot.py` and the Java tests'
`FirstOrderRobot`, in simulated time. The Java library's `ScenarioTraceTest` holds its trace to
the one committed in `tests/e2e/traces`, and the Python tests compare their own trace with it.
`tests/e2e/traces/motors.json` holds the drive motors the Java library's WPILib gives, which the
Python tests use in place of their own WPILib's. `tests/unit_test.py` holds what only the Python
library has and what no scenario reaches.

Make the Python environment:

```
uv venv --python 3.15 .venv
uv pip install --python .venv -r requirements.txt -r requirements-test.txt
```

Then, from the repository's root:

- `ninja check` runs the Java library's build and tests, then the Python tests with coverage,
  failing below what `tools/check_coverage.py` asks.
- `ninja mutate` runs mutmut on the Python library.

After changing a scenario or the Java library, write the traces again from `pathplannerlib`:
`PARITY_WRITE=1 ./gradlew test --tests 'com.pathplanner.lib.e2e.*'`.

Gradle needs a JDK that can fetch from WPILib's Maven repository in `JAVA_HOME`.
