"""
Runs a scenario in the Python library and returns its trace, the same as the Java tests'
ScenarioRunner does in the Java library.

A scenario is a JSON file in scenarios/: the project whose src/main/deploy holds the files the
library reads, the robot, and the steps. Each step is an operation the runner performs; what it
records goes into the trace as [label, value] records, a value being a number, a string, a
boolean, null or a list of them. The Java runner performs the same operations and writes its
trace to traces/; this test compares the two.
"""
import json
import math
import pathlib

import commands2
import hal
import wpilib.simulation as sim
from wpimath import ChassisVelocities, DCMotor, Pose2d, Rotation2d, Translation2d

import pathplannerlib.auto
import pathplannerlib.config
import pathplannerlib.path
import pathplannerlib.pathfinders
from pathplannerlib.auto import AutoBuilder, NamedCommands, PathPlannerAuto
from pathplannerlib.config import PIDConstants, RobotConfig
from pathplannerlib.controller import PPHolonomicDriveController, PPLTVController
from pathplannerlib.events import EventScheduler, EventTrigger, PointTowardsZoneTrigger
from pathplannerlib.logging import PathPlannerLogging
from pathplannerlib.path import PathPlannerPath
from pathplannerlib.pathfinding import Pathfinding

from .robot import FirstOrderRobot

E2E = pathlib.Path(__file__).resolve().parent
# The repository's root, found by looking up for it, since mutmut runs the tests from a copy.
ROOT = next(p for p in E2E.parents if (p / 'examples' / 'java').is_dir())
DT = 0.02

# The modules that read the deploy directory, each of which imported get_deploy_directory itself.
_DEPLOY_READERS = (pathplannerlib.config, pathplannerlib.path, pathplannerlib.auto,
                   pathplannerlib.pathfinders)

# The Python library's DCMotor factory for each motor type, and the Java one's name for it.
_MOTORS = {
    'kraken_x60': 'krakenX60', 'kraken_x60_foc': 'krakenX60FOC', 'falcon500': 'falcon500',
    'falcon500_foc': 'falcon500FOC', 'neo_vortex': 'vortex', 'neo': 'NEO', 'cim': 'CIM',
    'mini_cim': 'miniCIM',
}


class JavaMotors:
    """DCMotor's factories, giving the Java library's WPILib constants for each motor type."""

    def __init__(self, constants: dict):
        self._constants = constants

    def __getattr__(self, name):
        java_name = _MOTORS[name]
        return lambda num_motors: DCMotor(*self._constants[java_name], num_motors)


def value(v):
    """The value recorded for v: numbers, strings, booleans, null and lists of them."""
    if v is None or isinstance(v, (bool, str)):
        return v
    if isinstance(v, (int, float)):
        v = float(v)
        if math.isnan(v):
            return 'NaN'
        if math.isinf(v):
            return 'Infinity' if v > 0 else '-Infinity'
        return v
    if isinstance(v, Pose2d):
        return [v.x, v.y, v.rotation().radians()]
    if isinstance(v, Translation2d):
        return [v.x, v.y]
    if isinstance(v, Rotation2d):
        return v.radians()
    if isinstance(v, ChassisVelocities):
        return [v.vx, v.vy, v.omega]
    if isinstance(v, (list, tuple)):
        return [value(x) for x in v]
    raise TypeError(f'No recorded value for {type(v).__name__}')


def feedforwards(ff) -> list:
    if ff is None:
        return None
    return [list(ff.accelerationsMPS), list(ff.forcesNewtons), list(ff.torqueCurrentsAmps),
            list(ff.robotRelativeForcesXNewtons), list(ff.robotRelativeForcesYNewtons)]


def trajectory_state(s) -> list:
    return [s.timeSeconds, value(s.pose), value(s.fieldSpeeds), s.linearVelocity,
            value(s.heading), feedforwards(s.feedforwards)]


def reset_library() -> None:
    """Puts the library's and the scheduler's static state back as it was at import."""
    commands2.CommandScheduler.reset_instance()
    AutoBuilder._configured = False
    AutoBuilder._pathFollowingCommandBuilder = None
    AutoBuilder._getPose = None
    AutoBuilder._resetPose = None
    AutoBuilder._shouldFlipPath = None
    AutoBuilder._isHolonomic = False
    AutoBuilder._pathfindingConfigured = False
    AutoBuilder._pathfindToPoseCommandBuilder = None
    AutoBuilder._pathfindThenFollowPathCommandBuilder = None
    NamedCommands._namedCommands.clear()
    PathPlannerPath._pathCache.clear()
    PathPlannerPath._choreoPathCache.clear()
    PathPlannerLogging._logCurrentPose = None
    PathPlannerLogging._logTargetPose = None
    PathPlannerLogging._logActivePath = None
    PPHolonomicDriveController.clearFeedbackOverrides()
    PPHolonomicDriveController.setRotationTargetOverride(None)
    EventTrigger._eventConditions.clear()
    PointTowardsZoneTrigger._zoneConditions.clear()
    EventScheduler._eventLoop.clear()
    Pathfinding._pathfinder = None


class Runner:
    def __init__(self, scenario: dict, motors: dict):
        self.scenario = scenario
        self.motors = motors
        self.deploy = ROOT / scenario['project'] / 'src' / 'main' / 'deploy'
        self.trace: list = []
        self.objects: dict = {}
        self.robot = FirstOrderRobot(scenario['robot'])
        self.config = None
        self.cycle = 0
        self.flip = False

    def record(self, label: str, v) -> None:
        self.trace.append([label, value(v)])

    def run(self, monkeypatch) -> list:
        for module in _DEPLOY_READERS:
            monkeypatch.setattr(module, 'get_deploy_directory', lambda: str(self.deploy))
        monkeypatch.setattr(pathplannerlib.config, 'DCMotor', JavaMotors(self.motors))
        reset_library()
        sim.pause_timing()
        sim.DriverStationSim.set_enabled(True)
        sim.DriverStationSim.set_robot_mode(hal.RobotMode.AUTONOMOUS)
        sim.DriverStationSim.notify_new_data()
        try:
            for step in self.scenario['steps']:
                getattr(self, 'op_' + step['op'])(step)
        finally:
            reset_library()
            sim.DriverStationSim.set_enabled(False)
            sim.DriverStationSim.notify_new_data()
            sim.resume_timing()
        return self.trace

    # The operations, each named as the scenario's "op".

    def op_config(self, step: dict) -> None:
        c = RobotConfig.fromGUISettings()
        self.config = c
        m = c.moduleConfig
        self.record('config', [c.massKG, c.MOI, c.isHolonomic, float(c.numModules),
                               value(c.moduleLocations), c.modulePivotDistance,
                               c.wheelFrictionForce, c.maxTorqueFriction, m.wheelRadiusMeters,
                               m.maxDriveVelocityMPS, m.wheelCOF, m.driveCurrentLimit,
                               m.maxDriveVelocityRadPerSec, m.torqueLoss])

    def op_path(self, step: dict) -> None:
        if step.get('choreo'):
            if 'split' in step:
                path = PathPlannerPath.fromChoreoTrajectory(step['name'], step['split'])
            else:
                path = PathPlannerPath.fromChoreoTrajectory(step['name'])
        else:
            path = PathPlannerPath.fromPathFile(step['name'])
        self.objects[step.get('as', step['name'])] = path
        self.record('path.points', [[p.position.x, p.position.y, p.distanceAlongPath, p.maxV]
                                    for p in path.getAllPathPoints()])

    def op_trajectory(self, step: dict) -> None:
        path = self.objects[step['path']]
        speeds = ChassisVelocities(*step.get('start', [0.0, 0.0, 0.0]))
        rotation = step.get('rotation', 'ideal')
        if rotation == 'ideal':
            rotation = path.getIdealStartingState().rotation
        else:
            rotation = Rotation2d(rotation)
        t = path.generateTrajectory(speeds, rotation, self.config)
        self.objects[step.get('as', 'trajectory')] = t
        self.record('trajectory.states', [trajectory_state(s) for s in t.getStates()])

    def op_autoBuilder(self, step: dict) -> None:
        spec = step['controller']
        if spec['type'] == 'holonomic':
            controller = PPHolonomicDriveController(PIDConstants(*spec['translation']),
                                                    PIDConstants(*spec['rotation']))
        else:
            controller = PPLTVController(DT, spec.get('maxVelocity', 9.0))
        self.flip = bool(step.get('flip', False))
        drive = commands2.Subsystem()
        self.objects['drive'] = drive
        AutoBuilder.configure(self.robot.pose, self.robot.reset_pose,
                              self.robot.robot_relative_speeds, self.robot.output, controller,
                              self.config, lambda: self.flip, drive)

    def op_followPath(self, step: dict) -> None:
        command = AutoBuilder.followPath(self.objects[step['path']])
        self.objects[step.get('as', 'command')] = command
        command.schedule()

    def op_run(self, step: dict) -> None:
        every = int(step.get('every', 1))
        cycles = int(round(step['seconds'] / DT))
        scheduler = commands2.CommandScheduler.get_instance()
        for _ in range(cycles):
            sim.step_timing(DT)
            self.robot.step(DT)
            scheduler.run()
            self.cycle += 1
            if self.cycle % every == 0:
                self.record('cycle', [float(self.cycle), value(self.robot.pose()),
                                      self.robot.command, feedforwards(self.robot.feedforwards)])

    def op_command(self, step: dict) -> None:
        self.robot.output(ChassisVelocities(*step['speeds']), None)

    def op_scheduled(self, step: dict) -> None:
        self.record('scheduled', self.objects[step['command']].is_scheduled())


def differences(expected: list, actual: list):
    """Yields where and by how much two traces differ, string and boolean mismatches as inf."""

    def walk(where, e, a):
        if isinstance(e, list):
            if not isinstance(a, list) or len(a) != len(e):
                yield where + ' length', math.inf
                return
            for i, (x, y) in enumerate(zip(e, a)):
                yield from walk(f'{where}[{i}]', x, y)
        elif e is None or isinstance(e, (bool, str)) or a is None or isinstance(a, (bool, str)):
            if e != a:
                yield f'{where}: Java {e!r}, Python {a!r}', math.inf
        else:
            yield where, abs(a - e)

    if len(expected) != len(actual):
        yield f'trace length: Java {len(expected)}, Python {len(actual)}', math.inf
    for i, (e, a) in enumerate(zip(expected, actual)):
        if e[0] != a[0]:
            yield f'record {i}: Java {e[0]!r}, Python {a[0]!r}', math.inf
            return
        yield from walk(f'record {i} {e[0]}', e[1], a[1])


def load(path: pathlib.Path):
    return json.loads(path.read_text())
