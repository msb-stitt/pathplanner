"""
The Python library against the Java library, on the example project's paths, made in
PathPlanner's GUI. The fixture holds the Java library's trajectories; the Java library's
TrajectoryParityTest holds it to that, and writes it again with PARITY_WRITE set.

The fixture also holds the drive motor the Java library's WPILib gives, and this test gives the
Python library the same one, so the two libraries are compared and not their WPILibs. WPILib
2027 alpha-7's Java Kraken X60 is 7.09 N m and 366 A at stall; RobotPy 2027.0.0a8's is
7.157 N m and 374.4 A.
"""
import json
import pathlib

import pytest
from wpimath import ChassisVelocities, DCMotor

import pathplannerlib.config
import pathplannerlib.path
from pathplannerlib.config import RobotConfig
from pathplannerlib.path import PathPlannerPath

ROOT = pathlib.Path(__file__).resolve().parents[2]
DEPLOY = ROOT / 'examples' / 'java' / 'src' / 'main' / 'deploy'
FIXTURE = pathlib.Path(__file__).parent / 'parity' / 'java_trajectories.json'
JAVA = json.loads(FIXTURE.read_text())

# The largest difference allowed between a value the libraries give, in that value's own unit.
TOLERANCE = 1e-9


def _state(s) -> dict:
    ff = s.feedforwards
    return {
        'time': s.timeSeconds,
        'pose': [s.pose.x, s.pose.y, s.pose.rotation().radians()],
        'fieldSpeeds': [s.fieldSpeeds.vx, s.fieldSpeeds.vy, s.fieldSpeeds.omega],
        'linearVelocity': s.linearVelocity,
        'heading': s.heading.radians(),
        'accelerations': list(ff.accelerationsMPS),
        'forces': list(ff.forcesNewtons),
        'torqueCurrents': list(ff.torqueCurrentsAmps),
        'robotRelativeForcesX': list(ff.robotRelativeForcesXNewtons),
        'robotRelativeForcesY': list(ff.robotRelativeForcesYNewtons),
    }


def _differences(where: str, expected, actual):
    if isinstance(expected, list):
        assert len(actual) == len(expected), f'{where} length'
        for i, (e, a) in enumerate(zip(expected, actual)):
            yield from _differences(f'{where}[{i}]', e, a)
    elif isinstance(expected, dict):
        assert actual.keys() == expected.keys(), f'{where} keys'
        for key in expected:
            yield from _differences(f'{where}.{key}', expected[key], actual[key])
    else:
        yield where, abs(float(actual) - float(expected))


class _JavaMotors:
    """The motor the fixture names, built from the Java library's constants for it."""

    def __getattr__(self, name):
        motor = JAVA['motor']
        assert motor['type'] == 'krakenX60' and name == 'kraken_x60', name
        return lambda num_motors: DCMotor(*motor['constants'], num_motors)


@pytest.fixture
def example_project(monkeypatch):
    for module in (pathplannerlib.config, pathplannerlib.path):
        monkeypatch.setattr(module, 'get_deploy_directory', lambda: str(DEPLOY))
    monkeypatch.setattr(pathplannerlib.config, 'DCMotor', _JavaMotors())
    PathPlannerPath._pathCache.clear()
    yield
    PathPlannerPath._pathCache.clear()


@pytest.mark.parametrize('name', sorted(JAVA['paths']))
def test_trajectory_matches_java(example_project, name):
    expected = JAVA['paths'][name]
    config = RobotConfig.fromGUISettings()
    path = PathPlannerPath.fromPathFile(name)
    trajectory = path.generateTrajectory(ChassisVelocities(), path.getIdealStartingState().rotation,
                                         config)
    actual = [_state(s) for s in trajectory.getStates()]

    worst = max(_differences(name, expected, actual), key=lambda d: d[1])
    assert worst[1] <= TOLERANCE, f'{worst[0]} differs from the Java library by {worst[1]}'
