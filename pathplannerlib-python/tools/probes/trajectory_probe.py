"""
Status: illustrative.

Probe: for each trajectory mutant named on stdin, up to eight random trajectories that differ from
the original's by more than 1e-9: the path probe's random paths with a point-towards zone and event
markers, random start and end speeds and rotations, on the features, differential and cim_limit
robots, or those named, comma-separated, after the seed and the count. Run from
pathplannerlib-python with mutmut's mutants/ copy first on the path.
"""
import json
import math
import os
import random
import sys

sys.path.insert(0, 'mutants')
from mutmut.mutation.trampoline import set_mutant_under_test  # noqa: E402
from wpimath import ChassisVelocities, Rotation2d, Translation2d  # noqa: E402
import pathplannerlib.config as cfg  # noqa: E402
from pathplannerlib.path import (ConstraintsZone, EventMarker, GoalEndState, IdealStartingState,  # noqa: E402
                                 PathConstraints, PathPlannerPath, PointTowardsZone, RotationTarget, Waypoint)

ROBOTS = {}
for name in (sys.argv[3].split(',') if len(sys.argv) > 3 else ('features', 'differential', 'cim_limit')):
    cfg.get_deploy_directory = lambda n=name: os.path.abspath(f'tests/e2e/projects/{n}/src/main/deploy')
    ROBOTS[name] = cfg.RobotConfig.fromGUISettings()


def pos(rng, n):
    return round(rng.choice([rng.uniform(0, n - 1), round(rng.uniform(0, n - 1) * 20) / 20]), 3)


def case(rng):
    n = rng.choice([2, 2, 3])
    anchors = [(round(rng.uniform(0, 6), 2), round(rng.uniform(0, 4), 2)) for _ in range(n)]
    def ctl(a):
        r, t = rng.choice([0.01, 0.05, 0.3, 1.0, 3.0]) * rng.uniform(0.5, 1.5), rng.uniform(-3.14, 3.14)
        return (round(a[0] + r * math.cos(t), 3), round(a[1] + r * math.sin(t), 3))
    wps = [[None if i == 0 else ctl(a), a, None if i == n - 1 else ctl(a)] for i, a in enumerate(anchors)]
    targets = sorted([pos(rng, n) for _ in range(rng.randint(0, 3))])
    zone = sorted([pos(rng, n), pos(rng, n)]) if rng.random() < 0.5 else None
    point = sorted([pos(rng, n), pos(rng, n)]) + [rng.choice([0.0, 30.0])] if rng.random() < 0.4 else None
    markers = [[pos(rng, n), rng.choice([-1.0, pos(rng, n)])] for _ in range(rng.randint(0, 2))]
    speeds = [rng.choice([0.0, round(rng.uniform(-2, 2), 2)]) for _ in range(3)]
    return [wps, targets, zone, point, markers, rng.choice([0.0, 0.0, round(rng.uniform(0, 2), 2)]),
            round(rng.uniform(-3, 3), 2), speeds, rng.choice(list(ROBOTS)), rng.random() < 0.3]


def run(c):
    wps, targets, zone, point, markers, endV, rot, speeds, robot, reversed_ = c
    t = lambda p: None if p is None else Translation2d(*p)  # noqa: E731
    path = PathPlannerPath(
        [Waypoint(t(a), t(b), t(d)) for a, b, d in wps], PathConstraints(3.0, 3.0, 9.0, 12.0), None,
        GoalEndState(endV, Rotation2d(rot)), [RotationTarget(p, Rotation2d(p)) for p in targets],
        [PointTowardsZone('pz', Translation2d(3.0, 5.0), point[0], point[1], Rotation2d.from_degrees(point[2]))] if point else [],
        [ConstraintsZone(zone[0], zone[1], PathConstraints(1.0, 1.5, 3.0, 5.0))] if zone else [],
        [EventMarker(f'm{i}', a, b) for i, (a, b) in enumerate(markers)], reversed_)
    traj = path.generateTrajectory(ChassisVelocities(*speeds), Rotation2d(rot / 2), ROBOTS[robot])
    out = []
    for s in traj.getStates():
        f = s.feedforwards
        out += [s.timeSeconds, s.pose.x, s.pose.y, s.pose.rotation().radians(), s.linearVelocity, s.heading.radians(),
                s.fieldSpeeds.vx, s.fieldSpeeds.vy, s.fieldSpeeds.omega, s.deltaPos, s.deltaRot.radians()]
        out += [x for m in s.moduleStates for x in (m.velocity, m.angle.radians(), m.fieldAngle.radians(), m.deltaPos)]
        if f is not None:
            out += f.accelerationsMPS + f.forcesNewtons + f.torqueCurrentsAmps + f.robotRelativeForcesXNewtons + f.robotRelativeForcesYNewtons
    events = [(type(e).__name__, e.getTimestamp(), getattr(e, '_name', None), getattr(e, '_value', None)) for e in traj.getEvents()]
    return out, events


def outcome(c):
    try:
        return run(c)
    except Exception as e:
        return repr(type(e))


def differs(a, b):
    if isinstance(a, str) or isinstance(b, str):
        return a != b
    if len(a[0]) != len(b[0]) or a[1] != b[1]:
        return True
    for x, y in zip(a[0], b[0]):
        if math.isnan(x) != math.isnan(y) or (not math.isnan(x) and (math.isinf(x) or math.isinf(y)) and x != y):
            return True
        if not math.isnan(x) and not math.isinf(x) and abs(x - y) > 1e-9:
            return True
    return False


def main():
    rng = random.Random(int(sys.argv[1]))
    cases = [case(rng) for _ in range(int(sys.argv[2]))]
    set_mutant_under_test('')
    originals = [outcome(c) for c in cases]
    print('ORIGINAL errors', sum(isinstance(o, str) for o in originals), 'of', len(cases), file=sys.stderr)
    for line in sys.stdin:
        name = line.split()[-1]
        set_mutant_under_test(name)
        found = [c for c, o in zip(cases, originals) if differs(outcome(c), o)][:8]
        set_mutant_under_test('')
        print(('DIFFERS ' if found else 'same ') + name.split('ǁ')[-1], json.dumps(found))
        sys.stdout.flush()


main()
