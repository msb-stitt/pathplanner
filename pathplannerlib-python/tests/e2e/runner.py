"""
Runs a scenario in the Python library and returns its trace, the same as the Java tests'
ScenarioRunner does in the Java library.

A scenario is a JSON file in scenarios/: the project whose src/main/deploy holds the files the
library reads, the robot, and the steps. Each step is an operation the runner performs; what it
records goes into the trace as [label, value] records, a value being a number, a string, a
boolean, null or a list of them. With "reports" true, the library's error, warning and usage
reports are recorded too. The Java runner performs the same operations and writes its
trace to traces/; this test compares the two.
"""
import enum
import json
import math
import threading
import time
import pathlib

import commands2
from pathplannerlib.util.swerve import SwerveSetpoint, SwerveSetpointGenerator
import hal
import wpilib
import wpilib.simulation as sim
import numpy as np
from wpimath import ChassisVelocities, DCMotor, Pose2d, Rotation2d, SwerveModuleVelocity, Translation2d

import pathplannerlib.auto
import pathplannerlib.config
import pathplannerlib.path
import pathplannerlib.pathfinders
from pathplannerlib.auto import AutoBuilder, NamedCommands, PathPlannerAuto
from pathplannerlib.config import PIDConstants, RobotConfig
from pathplannerlib.controller import PPHolonomicDriveController, PPLTVController
from pathplannerlib.events import (Event, EventScheduler, EventTrigger, OneShotTriggerEvent,
                                   PointTowardsZoneTrigger, TriggerEvent)
from pathplannerlib.logging import PathPlannerLogging
from pathplannerlib.path import (ConstraintsZone, EventMarker, GoalEndState, IdealStartingState,
                                 PathConstraints, PathPlannerPath, PathPoint, PointTowardsZone,
                                 RotationTarget, Waypoint)
from pathplannerlib.trajectory import (PathPlannerTrajectory, PathPlannerTrajectoryState,
                                       SwerveModuleTrajectoryState)
from pathplannerlib.util import DriveFeedforwards, FieldSymmetry, FlippingUtil
from pathplannerlib.pathfinders import GridPosition, LocalADStar
from pathplannerlib.pathfinding import Pathfinding
from pathplannerlib.commands import FollowPathCommand
from pathplannerlib.telemetry import PPLibTelemetry
from ntcore import NetworkTableInstance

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


def radians(r: Rotation2d) -> float:
    """
    A rotation's radians, one within 1e-9 of -pi given as its value plus 2 pi, so that the same
    rotation either side of the cut at pi, as the sign of a zero in atan2 decides, is recorded alike.
    The same as the Java runner's.
    """
    a = r.radians()
    return a + 2 * math.pi if a < -math.pi + 1e-9 else a


def value(v):
    """The value recorded for v: numbers, strings, booleans, null and lists of them."""
    if v is None or isinstance(v, (bool, str)):
        return v
    if isinstance(v, enum.Enum):
        return v.name
    if isinstance(v, (int, float)):
        v = float(v)
        if math.isnan(v):
            return 'NaN'
        if math.isinf(v):
            return 'Infinity' if v > 0 else '-Infinity'
        return v
    if isinstance(v, Pose2d):
        return value([v.x, v.y, radians(v.rotation())])
    if isinstance(v, Translation2d):
        return value([v.x, v.y])
    if isinstance(v, Rotation2d):
        return radians(v)
    if isinstance(v, ChassisVelocities):
        return value([v.vx, v.vy, v.omega])
    if isinstance(v, (list, tuple)) and v and all(isinstance(x, Event) for x in v):
        return events(v)
    if isinstance(v, (list, tuple)):
        return [value(x) for x in v]
    if isinstance(v, np.ndarray):
        return [value(float(x)) for x in v.tolist()]
    return library_value(v)


def library_value(v):
    """The value recorded for one of the library's own types, the same as the Java runner's."""
    if isinstance(v, PathPlannerTrajectoryState):
        return ['PathPlannerTrajectoryState'] + trajectory_state(v, full=True)
    if isinstance(v, SwerveModuleTrajectoryState):
        return ['SwerveModuleTrajectoryState', v.velocity, value(v.angle), value(v.fieldAngle),
                value(v.fieldPos), v.deltaPos]
    if isinstance(v, SwerveModuleVelocity):
        return ['SwerveModuleVelocity', v.velocity, value(v.angle)]
    if isinstance(v, DriveFeedforwards):
        return feedforwards(v)
    if isinstance(v, PathPlannerTrajectory):
        return ['PathPlannerTrajectory', v.getTotalTimeSeconds(), float(len(v.getStates()))]
    if isinstance(v, PathPlannerPath):
        return ['PathPlannerPath', float(v.numPoints())]
    if isinstance(v, PathPoint):
        return ['PathPoint', value(v.position), v.distanceAlongPath, value(v.maxV),
                value(v.rotationTarget), value(v.constraints), v.waypointRelativePos]
    if isinstance(v, RotationTarget):
        return ['RotationTarget', v.waypointRelativePosition, value(v.target)]
    if isinstance(v, PathConstraints):
        return ['PathConstraints', value(v.maxVelocityMps), value(v.maxAccelerationMpsSq),
                value(v.maxAngularVelocityRps), value(v.maxAngularAccelerationRpsSq),
                v.nominalVoltage, v.unlimited]
    if isinstance(v, GoalEndState):
        return ['GoalEndState', v.velocity, value(v.rotation)]
    if isinstance(v, IdealStartingState):
        return ['IdealStartingState', v.velocity, value(v.rotation)]
    if isinstance(v, ConstraintsZone):
        return ['ConstraintsZone', v.minWaypointPos, v.maxWaypointPos, value(v.constraints)]
    if isinstance(v, PointTowardsZone):
        return ['PointTowardsZone', v.name, value(v.targetPosition), value(v.rotationOffset),
                v.minWaypointRelativePos, v.maxWaypointRelativePos]
    if isinstance(v, EventMarker):
        return ['EventMarker', v.triggerName, v.waypointRelativePos, v.endWaypointRelativePos,
                value(v.command)]
    if isinstance(v, GridPosition):
        return ['GridPosition', float(v.x), float(v.y)]
    if isinstance(v, Waypoint):
        return ['Waypoint', value(v.prevControl), value(v.anchor), value(v.nextControl)]
    if isinstance(v, OneShotTriggerEvent):
        return ['OneShotTriggerEvent', v.getTimestamp(), v.getEventName()]
    if isinstance(v, TriggerEvent):
        return ['TriggerEvent', v.getTimestamp(), v.getEventName(), v.getValue()]
    if isinstance(v, Event):
        return [type(v).__name__, v.getTimestamp()]
    if isinstance(v, commands2.Command):
        return ['Command', v.get_name()]
    return ['?', type(v).__name__]


def events(v) -> list:
    """
    A list of events: whether it is in time order, and its events in time order, those of equal
    time by type and then by their record. Java orders a trajectory's events of equal time by its
    PriorityQueue's heap, Python by a stable sort; both handle them in the same cycle.
    """
    times = [e.getTimestamp() for e in v]
    ordered = all(a <= b for a, b in zip(times, times[1:]))
    recorded = sorted((value(e) for e in v),
                      key=lambda r: (r[1], r[0], json.dumps(r, separators=(',', ':'))))
    return ['events', ordered, recorded]


def feedforwards(ff) -> list:
    if ff is None:
        return None
    return [list(ff.accelerationsMPS), list(ff.forcesNewtons), list(ff.torqueCurrentsAmps),
            list(ff.robotRelativeForcesXNewtons), list(ff.robotRelativeForcesYNewtons)]


def trajectory_state(s, full: bool = False) -> list:
    """
    A state's public fields, and with full its protected ones in Java too: its module states, none
    where it has none, as Java's null and Python's empty list.
    """
    state = [s.timeSeconds, value(s.pose), value(s.fieldSpeeds), s.linearVelocity,
             value(s.heading), feedforwards(s.feedforwards)]
    if full:
        state += [s.deltaPos, value(s.deltaRot), value(s.moduleStates or None),
                  value(s.constraints), s.waypointRelativePos]
    return state


def holonomic_controller(spec: dict) -> PPHolonomicDriveController:
    """
    A holonomic controller of the translation and rotation gains, each [kP, kI, kD] and an i-zone
    after them if given, and the period if given. The same as the Java runner's.
    """
    t, r = PIDConstants(*spec['translation']), PIDConstants(*spec['rotation'])
    if 'period' in spec:
        return PPHolonomicDriveController(t, r, spec['period'])
    return PPHolonomicDriveController(t, r)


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
    PathPlannerAuto.setCurrentTrajectory(None)
    PPLibTelemetry._compMode = False
    FlippingUtil.symmetryType = FieldSymmetry.kRotational
    FlippingUtil.fieldSizeX = 16.54
    FlippingUtil.fieldSizeY = 8.07
    # The instance counts the usage reports carry, which each scenario starts from 0
    import pathplannerlib.commands
    for cls in (PathPlannerPath, PathPlannerAuto, pathplannerlib.commands.PathfindingCommand):
        cls._instances = 0


def _classes() -> dict:
    """The library's classes by their Java names, which the scenarios use."""
    import pathplannerlib.commands
    import pathplannerlib.controller
    import pathplannerlib.events
    import pathplannerlib.pathfinding
    import pathplannerlib.telemetry
    import pathplannerlib.trajectory
    import pathplannerlib.util
    import pathplannerlib.util.swerve
    modules = (pathplannerlib.auto, pathplannerlib.commands, pathplannerlib.config,
               pathplannerlib.controller, pathplannerlib.events, pathplannerlib.logging,
               pathplannerlib.path, pathplannerlib.pathfinders, pathplannerlib.pathfinding,
               pathplannerlib.telemetry, pathplannerlib.trajectory, pathplannerlib.util,
               pathplannerlib.util.swerve)
    classes = {}
    for module in modules:
        for name, v in vars(module).items():
            if isinstance(v, type) and v.__module__ == module.__name__:
                classes[name] = v
    # Java's GeometryUtil is the Python util module's functions.
    classes['GeometryUtil'] = pathplannerlib.util
    return classes


CLASSES = _classes()

# The getters pathInfo records, the same as the Java runner's.
PATH_GETTERS = ('getStartingHolonomicPose', 'getStartingDifferentialPose', 'getInitialHeading', 'isReversed', 'isChoreoPath', 'numPoints', 'getGlobalConstraints', 'getGoalEndState', 'getIdealStartingState', 'getEventMarkers', 'getWaypoints', 'getRotationTargets', 'getPointTowardsZones', 'getConstraintZones', 'getAllPathPoints', 'getPathPoses')


class Sleeps:
    """
    Stands in for pathfinders.py's time module and counts each planning thread's sleeps: a planner
    sleeps only when it has no request and no work left. Each thread has its own count, since the
    planners of earlier scenarios go on sleeping.
    """

    def __init__(self):
        self.counts: dict = {}

    def sleep(self, seconds: float) -> None:
        thread = threading.get_ident()
        self.counts[thread] = self.counts.get(thread, 0) + 1
        time.sleep(seconds)

    def count(self, thread: threading.Thread) -> int:
        return self.counts.get(thread.ident, 0)


SLEEPS = Sleeps()


def settle(pathfinder: LocalADStar, timeout: float = 20.0) -> None:
    """
    Waits for the pathfinder's last plan: until it has taken every request and then slept, so that
    the plan a scenario reads is its final one, whatever the thread's timing. The same as the Java
    runner's.
    """
    deadline = time.monotonic() + timeout

    def busy() -> bool:
        with pathfinder._requestLock:
            return pathfinder._requestReset or pathfinder._requestMinor or pathfinder._requestMajor

    while time.monotonic() < deadline:
        if not busy():
            thread = pathfinder._planningThread
            seen = SLEEPS.count(thread)
            while SLEEPS.count(thread) == seen and time.monotonic() < deadline:
                time.sleep(0.001)
            if SLEEPS.count(thread) != seen and not busy():
                return
        time.sleep(0.001)
    raise TimeoutError('The pathfinder did not settle: reset %s, minor %s, major %s, eps %s' % (
        pathfinder._requestReset, pathfinder._requestMinor, pathfinder._requestMajor,
        getattr(pathfinder, '_eps', None)))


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

    def sort_reports(self, mark: int) -> None:
        """Sorts the reports recorded since mark by kind and then message, as the Java runner does."""
        self.trace[mark:] = sorted(self.trace[mark:], key=lambda r: (r[0], str(r[1][0])))

    def run(self, monkeypatch) -> list:
        for module in _DEPLOY_READERS:
            monkeypatch.setattr(module, 'get_deploy_directory', lambda: str(self.deploy))
        monkeypatch.setattr(pathplannerlib.config, 'DCMotor', JavaMotors(self.motors))
        monkeypatch.setattr(pathplannerlib.pathfinders, 'time', SLEEPS)
        if self.scenario.get('reports') is True:
            self.report_on(monkeypatch)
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

    def report_on(self, monkeypatch) -> None:
        """
        Records the error, warning and usage reports made on this thread, as the Java runner does:
        a message with the deploy directory written as <deploy>, and a usage report as the resource
        and data WPILib's UsageReporting passes on.
        """
        import pathplannerlib.commands
        thread = threading.get_ident()

        def reporter(kind):
            def report(message, printTrace=False):
                if threading.get_ident() == thread:
                    message = message.replace(str(self.deploy), '<deploy>')
                    self.record('report.' + kind, [message, printTrace])
            return report

        def usage(resource, *rest):
            if threading.get_ident() == thread:
                count, data = rest if len(rest) == 2 else (None, rest[0])
                self.record('report.usage', [resource if count is None else f'{resource}[{count}]',
                                             data])

        monkeypatch.setattr(pathplannerlib.auto, 'report_error', reporter('error'))
        monkeypatch.setattr(pathplannerlib.auto, 'report_warning', reporter('warning'))
        for module in (pathplannerlib.auto, pathplannerlib.commands, pathplannerlib.path):
            monkeypatch.setattr(module, 'report_usage', usage)

    # The operations, each named as the scenario's "op".

    def op_config(self, step: dict) -> None:
        try:
            c = RobotConfig.fromGUISettings()
        except ValueError as e:
            self.record('config', ['error', str(e)] if step.get('message') is True else ['error'])
            return
        self.config = c
        self.objects['config'] = c
        m = c.moduleConfig
        self.record('config', [c.massKG, c.MOI, c.isHolonomic, float(c.numModules),
                               value(c.moduleLocations), c.modulePivotDistance,
                               c.wheelFrictionForce, c.maxTorqueFriction, m.wheelRadiusMeters,
                               m.maxDriveVelocityMPS, m.wheelCOF, m.driveCurrentLimit,
                               m.maxDriveVelocityRadPerSec, m.torqueLoss])

    def op_path(self, step: dict) -> None:
        try:
            path = self.load_path(step)
        except Exception:
            self.record('path.points', ['error'])
            return
        self.objects[step.get('as', step['name'])] = path
        self.record('path.points', [[p.position.x, p.position.y, p.distanceAlongPath, p.maxV]
                                    for p in path.getAllPathPoints()])

    def load_path(self, step: dict):
        if step.get('choreo'):
            if 'split' in step:
                path = PathPlannerPath.fromChoreoTrajectory(step['name'], step['split'])
            else:
                path = PathPlannerPath.fromChoreoTrajectory(step['name'])
        else:
            path = PathPlannerPath.fromPathFile(step['name'])
        return path

    def op_namedCommand(self, step: dict) -> None:
        """Registers a named command that records when it starts and ends, and runs for seconds."""
        name = step['name']
        cycles = int(round(float(step.get('seconds', 0.0)) / DT))
        started = [0]
        # Its executes counted and recorded at its end, where the step asks
        executes = [0]
        count = step.get('executes') is True

        def initialize():
            started[0] = self.cycle
            self.record('start ' + name, float(self.cycle))

        def execute():
            executes[0] += 1

        def end(interrupted):
            self.record('end ' + name, [float(self.cycle), interrupted] + ([float(executes[0])] if count else []))

        requirements = [self.subsystem(n) for n in step.get('requires', [])]
        command = commands2.FunctionalCommand(initialize, execute, end,
                                              lambda: self.cycle - started[0] >= cycles,
                                              *requirements)
        NamedCommands.registerCommand(name, command)

    def subsystem(self, name: str) -> commands2.Subsystem:
        """The scenario's subsystem of that name, made the first time it is named."""
        if name not in self.objects:
            self.objects[name] = commands2.Subsystem()
        return self.objects[name]

    def reset_pose(self, pose) -> None:
        """Records a pose reset, and resets the robot unless the pose is None."""
        self.record('resetPose', [float(self.cycle), pose])
        if pose is not None:
            self.robot.reset_pose(pose)

    def op_eventTrigger(self, step: dict) -> None:
        """Records when an EventTrigger, or a PointTowardsZoneTrigger if zone, turns on and off."""
        name = step['name']
        kind = 'zone' if step.get('zone') else 'trigger'
        trigger = PointTowardsZoneTrigger(name) if step.get('zone') else EventTrigger(name)
        trigger.on_true(commands2.InstantCommand(
            lambda: self.record(kind + ' ' + name, [float(self.cycle), True])))
        trigger.on_false(commands2.InstantCommand(
            lambda: self.record(kind + ' ' + name, [float(self.cycle), False])))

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
        full = bool(step.get('full', False))
        self.record('trajectory.states', [trajectory_state(s, full) for s in t.getStates()])

    def op_autoBuilder(self, step: dict) -> None:
        spec = step['controller']
        if spec['type'] == 'holonomic':
            controller = holonomic_controller(spec)
        else:
            controller = PPLTVController(DT)
        self.objects['controller'] = controller
        self.flip = bool(step.get('flip', False))
        drive = commands2.Subsystem()
        self.objects['drive'] = drive
        AutoBuilder.configure(self.robot.pose, self.reset_pose,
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
            if step.get('settle') and Pathfinding._pathfinder is not None:
                settle(Pathfinding._pathfinder)
            scheduler.run()
            self.cycle += 1
            if self.cycle % every == 0:
                self.record('cycle', [float(self.cycle), value(self.robot.pose()),
                                      self.robot.command, feedforwards(self.robot.feedforwards)])

    def arg(self, a):
        """A call's argument from its JSON, the same as the Java runner's."""
        if isinstance(a, list):
            return [self.arg(x) for x in a]
        if not isinstance(a, dict):
            return a
        (kind, v), = a.items()
        if kind == 'ref':
            return self.objects[v]
        if kind == 'pose':
            return Pose2d(v[0], v[1], Rotation2d(v[2]))
        if kind == 'translation':
            return Translation2d(v[0], v[1])
        if kind == 'pair':
            return (Translation2d(*v[0]), Translation2d(*v[1]))
        if kind == 'rotation':
            return Rotation2d(v)
        if kind == 'speeds':
            return ChassisVelocities(*v)
        if kind == 'list':
            return [self.arg(x) for x in v]
        if kind == 'constraints':
            return PathConstraints(*v)
        if kind == 'goal':
            return GoalEndState(v[0], Rotation2d(v[1]))
        if kind == 'ideal':
            return IdealStartingState(v[0], Rotation2d(v[1]))
        if kind == 'moduleVelocity':
            return SwerveModuleVelocity(v[0], Rotation2d(v[1]))
        if kind == 'int':
            return int(v)
        if kind == 'enum':
            return getattr(CLASSES[v[0]], v[1])
        raise ValueError(f'No argument of kind {kind}')

    def store_and_record(self, step: dict, label: str, call) -> None:
        try:
            result = call()
        except Exception as e:
            # The library's message too, where the step asks
            self.record(label, ['error', str(e)] if step.get('message') is True else ['error'])
            return
        if 'as' in step:
            self.objects[step['as']] = result
        if step.get('record', True):
            self.record(label, result)

    def op_new(self, step: dict) -> None:
        cls = CLASSES[step['class']]
        # pyArgs, where Python's constructor takes Java's arguments in other places
        args = [self.arg(a) for a in step.get('pyArgs', step.get('args', []))]
        self.store_and_record(step, 'new ' + step['class'], lambda: cls(*args))

    def op_call(self, step: dict) -> None:
        target = self.objects[step['target']] if 'target' in step else CLASSES[step['class']]
        method = getattr(target, step.get('py', step['method']))
        args = [self.arg(a) for a in step.get('args', [])]
        self.store_and_record(step, 'call ' + step['method'], lambda: method(*args))

    def op_pathInfo(self, step: dict) -> None:
        for method in PATH_GETTERS:
            self.op_call({'target': step['path'], 'method': method})

    def op_command(self, step: dict) -> None:
        self.robot.output(ChassisVelocities(*step['speeds']), None)

    def op_setpoint(self, step: dict) -> None:
        """
        Runs the swerve setpoint generator from rest, or from startModules, through the commanded
        robot-relative speeds, each [vx, vy, omega, seconds], recording each setpoint.
        """
        if step.get('rotations'):
            generator = SwerveSetpointGenerator.from_rots_per_sec(self.config, step['maxSteer'])
        else:
            generator = SwerveSetpointGenerator(self.config, step['maxSteer'])
        n = self.config.numModules
        # From rest, or from the given module velocities, each [velocity, angle]
        if 'startModules' in step:
            modules = [SwerveModuleVelocity(v, Rotation2d(a)) for v, a in step['startModules']]
        else:
            modules = [SwerveModuleVelocity() for _ in range(n)]
        setpoint = SwerveSetpoint(self.config.toChassisSpeeds(modules), modules,
                                  DriveFeedforwards.zeros(n))
        voltage = step.get('voltage')
        if voltage == 'NaN':
            voltage = math.nan
        constraints = self.arg({'constraints': step['constraints']}) if 'constraints' in step else None
        every = int(step.get('every', 1))
        count = 0
        for vx, vy, omega, seconds in step['commands']:
            for _ in range(int(round(seconds / DT))):
                setpoint = generator.generateSetpoint(setpoint, ChassisVelocities(vx, vy, omega), DT,
                                                      voltage, constraints)
                count += 1
                if count % every == 0:
                    self.record('setpoint', [value(setpoint.robot_relative_speeds),
                                             value(setpoint.module_states),
                                             feedforwards(setpoint.feedforwards)])

    def op_pathfinder(self, step: dict) -> None:
        """Makes a LocalADStar from the project's navgrid.json, as Pathfinding's pathfinder."""
        pathfinder = LocalADStar()
        Pathfinding.setPathfinder(pathfinder)
        self.objects[step.get('as', 'pathfinder')] = pathfinder

    def op_settle(self, step: dict) -> None:
        settle(self.objects[step.get('pathfinder', 'pathfinder')])

    def op_schedule(self, step: dict) -> None:
        self.objects[step['command']].schedule()

    def op_enabled(self, step: dict) -> None:
        """Enables or disables the robot, as the driver station does."""
        sim.DriverStationSim.set_enabled(bool(step['value']))
        sim.DriverStationSim.notify_new_data()

    def op_eventLoop(self, step: dict) -> None:
        """Makes an event loop, polled only by a call to its poll."""
        self.objects[step['as']] = wpilib.EventLoop()

    def op_watch(self, step: dict) -> None:
        """Records when a stored Trigger turns on and off, under the step's label."""
        label = step['label']
        trigger = self.objects[step['trigger']]
        trigger.on_true(commands2.InstantCommand(
            lambda: self.record(label, [float(self.cycle), True])))
        trigger.on_false(commands2.InstantCommand(
            lambda: self.record(label, [float(self.cycle), False])))

    def op_logging(self, step: dict) -> None:
        """Records what PathPlannerLogging logs, for the callbacks the step names; the rest off."""
        def recorder(name):
            return lambda v: self.record('log.' + name, [float(self.cycle), value(v)])
        names = step.get('log', [])
        PathPlannerLogging.setLogCurrentPoseCallback(
            recorder('currentPose') if 'currentPose' in names else None)
        PathPlannerLogging.setLogTargetPoseCallback(
            recorder('targetPose') if 'targetPose' in names else None)
        PathPlannerLogging.setLogActivePathCallback(
            recorder('activePath') if 'activePath' in names else None)

    def op_telemetry(self, step: dict) -> None:
        """Records the values PPLibTelemetry last published, read by new subscribers."""
        nt = NetworkTableInstance.get_default()
        subscribers = [nt.get_double_array_topic('/PathPlanner/vel').subscribe([]),
                       nt.get_struct_topic('/PathPlanner/currentPose', Pose2d).subscribe(Pose2d()),
                       nt.get_struct_topic('/PathPlanner/targetPose', Pose2d).subscribe(Pose2d()),
                       nt.get_struct_array_topic('/PathPlanner/activePath', Pose2d).subscribe([])]
        self.record('telemetry', [s.get() for s in subscribers])
        for s in subscribers:
            s.close()

    def op_override(self, step: dict) -> None:
        """
        Hands one of PPHolonomicDriveController's override methods a supplier of the step's
        constant: a number, a pair of numbers for both axes, or a rotation's radians or null.
        """
        method = getattr(PPHolonomicDriveController, step['method'])
        v = step['value']
        if step['method'] == 'setRotationTargetOverride':
            target = None if v is None else Rotation2d(v)
            method(lambda: target)
        elif isinstance(v, list):
            method(lambda: v[0], lambda: v[1])
        else:
            method(lambda: v)

    def op_followPathAlone(self, step: dict) -> None:
        """
        Schedules a FollowPathCommand with no requirements and its own holonomic controller, so it
        runs beside another, its output recorded rather than driven.
        """
        spec = step['controller']
        controller = holonomic_controller(spec)
        label = step.get('label', 'alone')
        command = FollowPathCommand(
            self.objects[step['path']], self.robot.pose, self.robot.robot_relative_speeds,
            lambda speeds, ff: self.record(label, [float(self.cycle), speeds]), controller,
            self.config, lambda: self.flip)
        self.objects[step.get('as', 'alone')] = command
        command.schedule()

    def op_equals(self, step: dict) -> None:
        """Records whether a stored object equals another, or a number: == here, equals in Java."""
        self.record('equals', self.objects[step['a']] == self.arg(step['b']))

    def op_item(self, step: dict) -> None:
        """Stores an element of a stored list."""
        self.objects[step['as']] = self.objects[step['list']][step['index']]

    def op_field(self, step: dict) -> None:
        """
        Stores a field of a stored object, and records it if the step asks; py names Python's
        field, where its name is not Java's.
        """
        v = getattr(self.objects[step['target']], step.get('py', step['name']))
        if 'as' in step:
            self.objects[step['as']] = v
        if step.get('record') is True:
            self.record('field ' + step['name'], v)

    def op_setField(self, step: dict) -> None:
        """
        Sets one of the library's static fields, such as FlippingUtil's symmetry, or a field of a
        stored object.
        """
        target = self.objects[step['target']] if 'target' in step else CLASSES[step['class']]
        setattr(target, step['field'], self.arg(step['value']))

    def op_configureCustom(self, step: dict) -> None:
        """Configures AutoBuilder with a builder whose command records the path it was given."""
        def build(path):
            return commands2.InstantCommand(lambda: self.record('custom', path.name))
        self.flip = bool(step.get('flip', False))
        AutoBuilder.configureCustom(build, self.robot.pose, self.reset_pose,
                                    bool(step['holonomic']), lambda: self.flip)

    def op_chooser(self, step: dict) -> None:
        """
        Records the auto chooser's options and their commands, sorted since the files are listed
        in no set order, and the command it selects, with the project's auto names, also sorted. The reports made
        while it builds its autos are sorted by kind and message, for the same reason.
        """
        # With no default given, the builders' own default
        default = [step['default']] if 'default' in step else []
        keep = step.get('keep')
        mark = len(self.trace)
        try:
            if keep is None:
                chooser = AutoBuilder.buildAutoChooser(*default)
            else:
                chooser = AutoBuilder.buildAutoChooserWithOptionsModifier(
                    lambda autos: [a for a in autos if a.get_name() in keep], *default)
        except RuntimeError as e:
            self.sort_reports(mark)
            self.record('chooser', ['error', str(e)])
            return
        self.sort_reports(mark)
        options = [[name, chooser._values[name]] for name in sorted(chooser._values)]
        self.record('chooser', [sorted(AutoBuilder.getAllAutoNames()), options, chooser.get_selected()])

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
