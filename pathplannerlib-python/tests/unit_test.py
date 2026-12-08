"""
Unit tests of what only the Python library has, and of what no end-to-end scenario reaches. The
scenarios in e2e/ hold the rest of the library to the Java library.
"""
import itertools
import math
import os
import pathlib
import time

import commands2
import pytest
from wpimath import ChassisVelocities, DCMotor, Pose2d, Rotation2d, Translation2d

import pathplannerlib.auto
import pathplannerlib.config
import pathplannerlib.path
import pathplannerlib.pathfinders
from pathplannerlib.commands import PathfindingCommand, PathfindThenFollowPath
from pathplannerlib.config import ModuleConfig, PIDConstants, RobotConfig
from pathplannerlib.controller import PPHolonomicDriveController, PPLTVController
from pathplannerlib.path import GoalEndState, PathConstraints, PathPlannerPath, PathPoint
from pathplannerlib.pathfinders import GridPosition, LocalADStar
from pathplannerlib.pathfinding import Pathfinding
from pathplannerlib.events import OneShotTriggerEvent, TriggerEvent
from pathplannerlib.trajectory import PathPlannerTrajectory, PathPlannerTrajectoryState
from pathplannerlib.util import DriveFeedforwards, decimal_range, poseLerp

FEATURES = pathlib.Path(__file__).parent / 'e2e' / 'projects' / 'features' / 'src' / 'main' / 'deploy'
CONSTRAINTS = PathConstraints(2.0, 2.0, 3.0, 4.0)


def robot_config(**kwargs) -> RobotConfig:
    module = ModuleConfig(0.048, 5.45, 1.2, DCMotor.kraken_x60(1), 60.0, 1)
    return RobotConfig(74.088, 6.883, module, **kwargs)


def swerve_config() -> RobotConfig:
    return robot_config(moduleOffsets=[Translation2d(0.273, 0.273), Translation2d(0.273, -0.273),
                                       Translation2d(-0.273, 0.273), Translation2d(-0.273, -0.273)])


def command_arguments() -> tuple:
    """A pathfinding command's arguments before its requirements, with the robot at rest at (1, 1)."""
    return (CONSTRAINTS, lambda: Pose2d(1.0, 1.0, Rotation2d()), lambda: ChassisVelocities(),
            lambda speeds, feedforwards: None,
            PPHolonomicDriveController(PIDConstants(5.0), PIDConstants(5.0)), swerve_config(),
            lambda: False)


def test_robot_config_needs_module_offsets_or_a_trackwidth():
    with pytest.raises(ValueError, match=r'^Either moduleOffsets\(for swerve robots\) or trackwidthMeters\(for '
                                          r'diff drive robots\) must be given$'):
        robot_config()


def test_pathfinding_command_needs_a_target_path_or_pose():
    with pytest.raises(ValueError, match='^Either target_path or target_pose must be specified for '
                                         'PathfindingCommand$'):
        PathfindingCommand(*command_arguments())


def test_pathfinding_command_to_a_pose_stops_there_unless_given_an_end_speed():
    """
    Python alone defaults the goal's end speed, to 0 m/s as Java's AutoBuilder passes, so the
    command outputs zero speeds when it ends.
    """
    outputs = []
    arguments = list(command_arguments())
    arguments[3] = lambda speeds, feedforwards: outputs.append((speeds.vx, speeds.vy, speeds.omega))
    command = PathfindingCommand(*arguments, target_pose=Pose2d(5.0, 5.0, Rotation2d()))
    command.end(False)
    assert outputs == [(0.0, 0.0, 0.0)]


def test_pathfinding_command_takes_a_new_path_of_two_points(monkeypatch):
    """A new path of two points makes a trajectory of two states, with no state between to skip."""
    two = PathPlannerPath.fromPathPoints([PathPoint(Translation2d(1.0, 1.0)),
                                          PathPoint(Translation2d(1.1, 1.0))], CONSTRAINTS,
                                         GoalEndState(0.0, Rotation2d()))
    monkeypatch.setattr(Pathfinding, 'isNewPathAvailable', lambda: True)
    monkeypatch.setattr(Pathfinding, 'getCurrentPath', lambda constraints, goal: two)
    command = PathfindingCommand(*command_arguments(), target_pose=Pose2d(5.0, 5.0, Rotation2d()))
    command.initialize()
    command.execute()
    assert len(command._currentTrajectory.getStates()) == 2


def straight(*xs: float) -> PathPlannerPath:
    """A path of constrained points along y = 1 m, at each x given."""
    return PathPlannerPath.fromPathPoints([PathPoint(Translation2d(x, 1.0), constraints=CONSTRAINTS) for x in xs],
                                          CONSTRAINTS, GoalEndState(0.0, Rotation2d()))


def pathfinding_at(monkeypatch, pose: list, speeds: ChassisVelocities, paths: list,
                   **target) -> PathfindingCommand:
    """
    A pathfinding command, initialized with its robot at pose[0], which the test may move, and
    offered each of the paths in turn as a new path.
    """
    offered = list(paths)
    monkeypatch.setattr(Pathfinding, 'isNewPathAvailable', lambda: bool(offered))
    monkeypatch.setattr(Pathfinding, 'getCurrentPath', lambda constraints, goal: offered.pop(0))
    arguments = list(command_arguments())
    arguments[1] = lambda: pose[0]
    arguments[2] = lambda: speeds
    command = PathfindingCommand(*arguments, **(target or {'target_pose': Pose2d(5.0, 5.0, Rotation2d())}))
    command.initialize()
    return command


def test_pathfinding_takes_a_new_path_exactly_2_m_from_the_old_one_s_end(monkeypatch):
    """Updates stop nearer than 2 m to the end; at exactly 2 m, which no closed loop lands on, they go on."""
    old, new = straight(1.0, 2.0, 3.0), straight(1.0, 2.0, 4.0)
    command = pathfinding_at(monkeypatch, [Pose2d(1.0, 1.0, Rotation2d())], ChassisVelocities(), [old, new])
    command.execute()
    command.execute()
    assert command._currentPath is new


def test_pathfinding_finds_the_robot_between_the_states_nearest_it(monkeypatch):
    """
    The search for the two states nearest the robot stays with the first of two equally near, and
    reaches the last state. A robot exactly halfway between states, or past the last but one when a
    path arrives, is what no closed loop lands on.
    """
    path = straight(1.0, 2.0, 3.0)  # From 0.5 m/s, its states are at 0 s, 2 s and 6 s
    halfway = pathfinding_at(monkeypatch, [Pose2d(2.5, 1.0, Rotation2d())], ChassisVelocities(0.5, 0.0, 0.0), [path])
    halfway.execute()
    assert halfway._timeOffset == halfway._currentTrajectory.getState(1).timeSeconds
    beyond = pathfinding_at(monkeypatch, [Pose2d(3.2, 1.0, Rotation2d())], ChassisVelocities(0.5, 0.0, 0.0), [path])
    beyond.execute()
    assert beyond._timeOffset == beyond._currentTrajectory.getState(2).timeSeconds


def test_pathfinding_moves_on_a_loop_only_below_0_1_m_per_s(monkeypatch):
    """A robot at the path's start is moved on a loop if slower than 0.1 m/s; at exactly 0.1 m/s it is not."""
    command = pathfinding_at(monkeypatch, [Pose2d(1.0, 1.0, Rotation2d())], ChassisVelocities(0.1, 0.0, 0.0),
                             [straight(1.0, 2.0, 3.0)])
    command.execute()
    assert command._timeOffset == 0.0


def test_pathfinding_to_a_path_ends_when_stopped_exactly_on_its_start(monkeypatch):
    """The robot ends within its stopping distance, which is 0 m at rest, so exactly on the target."""
    pose = [Pose2d(1.0, 1.0, Rotation2d())]
    command = pathfinding_at(monkeypatch, pose, ChassisVelocities(), [], target_path=straight(5.0, 6.0))
    assert not command.is_finished()
    pose[0] = Pose2d(5.0, 1.0, Rotation2d())
    assert command.is_finished()


def test_pathfind_then_follow_joins_a_path_of_one_point_with_no_command():
    one = PathPlannerPath.fromPathPoints([PathPoint(Translation2d(1.0, 1.0))], CONSTRAINTS,
                                         GoalEndState(0.0, Rotation2d()))
    group = PathfindThenFollowPath(one, *command_arguments())
    join = group._commands[1]._supplier()
    assert join.get_name() == 'InstantCommand'


def test_pathfind_then_follow_requires_each_of_its_subsystems():
    """Its join command requires each subsystem given, as Java's, not the tuple of them."""
    drive = commands2.Subsystem()
    group = PathfindThenFollowPath(straight(2.0, 3.0), *command_arguments(), drive)
    assert group._commands[1].get_requirements() == {drive}
    assert group.get_requirements() == {drive}


class StoppedTimer:
    """A stand-in for the auto's trajectory timer, reading the time the test sets."""
    now = 0.0

    def get(self) -> float:
        return self.now

    def restart(self) -> None:
        pass


def test_auto_event_triggers_hold_their_limits_exactly(monkeypatch):
    """
    beforeEvent is high for an event later than now and less than the time given away, and
    distanceFromEvent within the distance given. Each is held at exactly its limit, where an event's
    time and place, taken from a trajectory, leave no scenario.
    """
    auto = pathplannerlib.auto.PathPlannerAuto(commands2.cmd.none())
    state = PathPlannerTrajectoryState()
    state.pose = Pose2d(1.0, 1.0, Rotation2d())
    PathPlannerAuto = pathplannerlib.auto.PathPlannerAuto
    PathPlannerAuto.setCurrentTrajectory(PathPlannerTrajectory(
        None, None, None, None, states=[state],
        events=[OneShotTriggerEvent(0.5, 'once'), TriggerEvent(0.5, 'zone', True)]))
    timer = StoppedTimer()
    monkeypatch.setattr(PathPlannerAuto, '_trajTimer', timer)
    monkeypatch.setattr(pathplannerlib.auto.AutoBuilder, 'getCurrentPose', lambda: Pose2d(1.0, 1.0, Rotation2d()))
    timer.now = 0.5
    assert not auto.beforeEvent('once', 1.0).get_as_boolean()
    assert not auto.beforeEvent('zone', 1.0).get_as_boolean()
    timer.now = 0.0
    assert not auto.beforeEvent('once', 0.5).get_as_boolean()
    assert PathPlannerAuto._withinDistance({'once': [Translation2d(1.0, 1.0)]}, 'once', 0.0)
    PathPlannerAuto.setCurrentTrajectory(None)


def test_auto_that_fails_to_read_reports_it(monkeypatch):
    """A file that opens and then fails to read, which no scenario's file does, as Java reports it."""
    def fails(*args, **kwargs):
        raise OSError(5, 'Input/output error')

    reports = []
    monkeypatch.setattr(pathplannerlib.auto.AutoBuilder, 'isConfigured', lambda: True)
    monkeypatch.setattr(pathplannerlib.auto, 'open', fails, raising=False)
    monkeypatch.setattr(pathplannerlib.auto, 'report_error', lambda *a: reports.append(a))
    auto = pathplannerlib.auto.PathPlannerAuto('Broken')
    assert reports == [('Failed to read file required by auto: Broken', True)]
    assert auto.get_name() == 'Broken'


def opened(monkeypatch, module) -> list:
    """The paths a module of the library opens, from the features project's deploy directory."""
    paths = []

    def recorded(path, *args, **kwargs):
        paths.append(path)
        return open(path, *args, **kwargs)

    monkeypatch.setattr(module, 'get_deploy_directory', lambda: str(FEATURES))
    monkeypatch.setattr(module, 'open', recorded, raising=False)
    return paths


def test_files_are_opened_by_their_names_case_and_all(monkeypatch):
    """
    The names of the files each loader opens, and of the autos folder it lists, letter for letter:
    macOS's file system finds a file whatever the case of its name, so the scenarios would pass on
    it with the case wrong.
    """
    PathPlannerPath.clearPathCache()
    path_files = opened(monkeypatch, pathplannerlib.path)
    PathPlannerPath.fromPathFile('Features')
    PathPlannerPath.fromChoreoTrajectory('Simple')
    PathPlannerPath.clearPathCache()
    auto_files = opened(monkeypatch, pathplannerlib.auto)
    monkeypatch.setattr(pathplannerlib.auto.AutoBuilder, 'isConfigured', lambda: True)
    pathplannerlib.auto.PathPlannerAuto('Waits')
    pathplannerlib.auto.PathPlannerAuto.getPathGroupFromAutoFile('Waits')
    listed = []
    listdir = os.listdir
    monkeypatch.setattr(pathplannerlib.auto.os, 'listdir', lambda folder: listed.append(folder) or listdir(folder))
    pathplannerlib.auto.AutoBuilder.getAllAutoNames()
    config_files = opened(monkeypatch, pathplannerlib.config)
    RobotConfig.fromGUISettings()
    assert path_files == [str(FEATURES / 'pathplanner' / 'paths' / 'Features.path'),
                          str(FEATURES / 'choreo' / 'Simple.traj')]
    assert auto_files == [str(FEATURES / 'pathplanner' / 'autos' / 'Waits.auto')] * 2
    assert listed == [str(FEATURES / 'pathplanner' / 'autos')]
    assert config_files == [str(FEATURES / 'pathplanner' / 'settings.json')]


def test_holonomic_controller_positional_error_is_the_last_translation_error():
    controller = PPHolonomicDriveController(PIDConstants(5.0), PIDConstants(5.0))
    target = PathPlannerTrajectoryState()
    target.pose = Pose2d(4.0, 5.0, Rotation2d())
    target.feedforwards = DriveFeedforwards.zeros(4)
    controller.reset(Pose2d(1.0, 1.0, Rotation2d()), ChassisVelocities())
    controller.calculateRobotRelativeSpeeds(Pose2d(1.0, 1.0, Rotation2d()), target)
    assert controller.getPositionalError() == pytest.approx(5.0)


def test_ltv_controller_positional_error_is_the_last_distance_to_the_target():
    controller = PPLTVController(0.02)
    target = PathPlannerTrajectoryState()
    target.pose = Pose2d(4.0, 5.0, Rotation2d())
    target.linearVelocity = 1.0
    controller.calculateRobotRelativeSpeeds(Pose2d(1.0, 1.0, Rotation2d()), target)
    assert controller.getPositionalError() == pytest.approx(5.0)
    controller.reset(Pose2d(), ChassisVelocities())
    assert controller.getPositionalError() == 0.0


def test_ltv_controller_takes_its_arguments_by_keyword():
    """Python alone can name WPILib's arguments; the controller is the same either way."""
    target = PathPlannerTrajectoryState()
    target.pose = Pose2d(4.0, 5.0, Rotation2d(0.3))
    target.linearVelocity = 1.0
    pose = Pose2d(1.0, 1.0, Rotation2d())
    by_position = PPLTVController(0.02).calculateRobotRelativeSpeeds(pose, target)
    by_keyword = PPLTVController(dt=0.02).calculateRobotRelativeSpeeds(pose, target)
    assert (by_keyword.vx, by_keyword.omega) == (by_position.vx, by_position.omega)


def test_pose_lerp_is_halfway_at_half():
    pose = poseLerp(Pose2d(0.0, 0.0, Rotation2d()), Pose2d(2.0, 4.0, Rotation2d(1.0)), 0.5)
    assert (pose.x, pose.y, pose.rotation().radians()) == pytest.approx((1.0, 2.0, 0.5))


def test_decimal_range_stops_before_its_end():
    """Ten values at most are read, so a range that does not end fails rather than hangs."""
    assert list(itertools.islice(decimal_range(0.0, 0.3, 0.1), 10)) == pytest.approx([0.0, 0.1, 0.2])
    assert list(itertools.islice(decimal_range(0.0, 0.25, 0.1), 10)) == pytest.approx([0.0, 0.1, 0.2])


def wait_until(condition, seconds: float = 10.0) -> None:
    """Waits until the condition holds, or fails after the time given."""
    deadline = time.monotonic() + seconds
    while not condition():
        assert time.monotonic() < deadline, 'timed out'
        time.sleep(0.01)


def idle(planner: LocalADStar) -> None:
    """Waits until the planning thread has no request left, and then for one of its sleeps."""
    wait_until(lambda: not (planner._requestReset or planner._requestMinor or planner._requestMajor))
    time.sleep(0.05)


@pytest.fixture
def planner(monkeypatch) -> LocalADStar:
    """An idle planner on the default grid, 16.54 m by 8.02 m in 0.2 m nodes with no obstacles."""
    monkeypatch.setattr(pathplannerlib.pathfinders, 'get_deploy_directory', lambda: '/nonexistent')
    p = LocalADStar()
    idle(p)
    return p


def test_planner_resets_alone_after_its_work_fails(planner):
    """
    A planning thread whose work fails asks for a reset, and with no major pass left, the reset is
    the next pass's only work. No input here makes the work fail, so its first pass fails.
    """
    calls = []
    work = planner._doWork

    def record(reset, minor, major, *args):
        calls.append((reset, minor, major))
        if len(calls) == 1:
            raise RuntimeError('the work failed')
        work(reset, minor, major, *args)

    planner._doWork = record
    planner.setStartPosition(Translation2d(5.0, 5.0))
    wait_until(lambda: (True, False, False) in calls)
    assert calls[0] == (False, True, False)


def test_planner_path_stops_after_200_steps(planner):
    """Two neighbours of zero cost, away from the goal, hold the walk between them."""
    start, goal = GridPosition(10, 10), GridPosition(50, 30)
    planner._reset(start, goal)
    planner._g[GridPosition(9, 10)] = 0.0
    planner._g[GridPosition(10, 10)] = 0.0
    path = planner._extractPath(start, goal, set())
    assert len(path) == 201
    assert goal not in path


def test_planner_raises_an_underconsistent_state_to_its_cost(planner):
    """
    A state whose cost, 0.5, is below its estimate is set to infinity and estimated again, ending
    at its cost to the goal beside it, 1.0.
    """
    start, goal = GridPosition(10, 10), GridPosition(12, 10)
    planner._reset(start, goal)
    s = GridPosition(11, 10)
    planner._g[s] = 0.5
    planner._rhs[s] = 5.0
    planner._open[s] = planner._key(s, start)
    planner._computeOrImprovePath(start, goal, set())
    assert planner._g[s] == planner._rhs[s] == 1.0


EDGE = pathlib.Path(__file__).parent / 'e2e' / 'projects' / 'pathfind_edge' / 'src' / 'main' / 'deploy'


@pytest.mark.parametrize('cell, free', [((0, 7), (0, 5)), ((1, 9), (0, 10)), ((20, 0), (19, 0)),
                                        ((21, 3), (20, 4)), ((11, 5), (9, 3)), ((12, 6), (10, 8))])
def test_planner_finds_the_free_cell_nearest_an_obstacle_in_its_search_order(monkeypatch, cell, free):
    """
    The free cell the planner takes for a start or goal in an obstacle, on pathfind_edge's grid:
    the first free cell met, searching each cell's neighbours by x and then y from -1 to 1, the
    cell itself among them. A path does not show it, since its end is the real goal.
    """
    monkeypatch.setattr(pathplannerlib.pathfinders, 'get_deploy_directory', lambda: str(EDGE))
    p = LocalADStar()
    idle(p)
    assert p._findClosestNonObstacle(GridPosition(*cell), p._requestObstacles) == GridPosition(*free)


def test_planner_reads_its_grid_by_name_on_a_thread_that_ends_with_the_program(monkeypatch):
    """
    The grid file's name letter for letter, as the other loaders' are checked, and the planning
    thread a daemon, so that a program ends while it plans.
    """
    files = opened(monkeypatch, pathplannerlib.pathfinders)
    monkeypatch.setattr(pathplannerlib.pathfinders, 'get_deploy_directory', lambda: str(EDGE))
    p = LocalADStar()
    idle(p)
    assert files == [str(EDGE / 'pathplanner' / 'navgrid.json')]
    assert p._planningThread.daemon


class _NoThread:
    """A planning thread that never runs, so a planner holds what it holds before its first plan."""

    def __init__(self, target, daemon):
        self.daemon = daemon

    def start(self) -> None:
        pass


def test_planner_before_its_thread_plans(monkeypatch):
    """
    As Java's planner before its thread plans: no new path, no path, and obstacles set on its empty
    path; and a new start or goal takes back a new path's offer until the thread plans for it.
    """
    monkeypatch.setattr(pathplannerlib.pathfinders, 'get_deploy_directory', lambda: str(EDGE))
    monkeypatch.setattr(pathplannerlib.pathfinders, 'Thread', _NoThread)
    p = LocalADStar()
    assert p.isNewPathAvailable() is False
    p.setDynamicObstacles([(Translation2d(1.0, 1.0), Translation2d(1.2, 1.2))], Translation2d(3.0, 3.0))
    assert p.getCurrentPath(CONSTRAINTS, GoalEndState(0.0, Rotation2d())) is None
    p._newPathAvailable = True
    p.setStartPosition(Translation2d(3.0, 3.0))
    assert p.isNewPathAvailable() is False
    p._newPathAvailable = True
    p.setGoalPosition(Translation2d(5.0, 3.0))
    assert p.isNewPathAvailable() is False


def test_planner_step_into_an_obstacle_collides(planner):
    a, b = GridPosition(1, 1), GridPosition(2, 1)
    assert planner._isCollision(a, b, {a})
    assert planner._isCollision(a, b, {b})
    assert math.isinf(planner._cost(a, b, {b}))


@pytest.mark.parametrize('ref, angle, unwrapped', [
    (0.0, 4.0, 4.0 - 2.0 * math.pi),
    (0.0, -4.0, -4.0 + 2.0 * math.pi),
    (1.0, 2.0, 2.0),
])
def test_setpoint_generator_unwraps_an_angle_to_within_pi_of_its_reference(ref, angle, unwrapped):
    """Each of _unwrapAngle's branches, away from the edges at ±π, which a scenario reaches on
    one platform's round-off and not another's."""
    from pathplannerlib.util.swerve import SwerveSetpointGenerator
    assert SwerveSetpointGenerator._unwrapAngle(ref, angle) == unwrapped
