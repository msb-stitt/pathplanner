"""
Status: illustrative.

Probe: for each path mutant named on stdin, up to eight random paths whose points differ from the
original's: two or three waypoints with random control points, rotation targets, on 0.05 steps or
not, and a constraint zone. Run from pathplannerlib-python with mutmut's mutants/ copy first on the path.
"""
import json
import random
import sys

sys.path.insert(0, 'mutants')
from mutmut.mutation.trampoline import set_mutant_under_test  # noqa: E402
from wpimath import Rotation2d, Translation2d  # noqa: E402
from pathplannerlib.path import (ConstraintsZone, GoalEndState, PathConstraints,  # noqa: E402
                                 PathPlannerPath, RotationTarget, Waypoint)


def case(rng):
    n = rng.choice([2, 2, 3])
    anchors = [(round(rng.uniform(0, 6), 2), round(rng.uniform(0, 4), 2)) for _ in range(n)]
    def ctl(a):
        r, t = rng.choice([0.01, 0.05, 0.3, 1.0, 3.0]) * rng.uniform(0.5, 1.5), rng.uniform(-3.14, 3.14)
        return (round(a[0] + r * __import__('math').cos(t), 3), round(a[1] + r * __import__('math').sin(t), 3))
    wps = [[None if i == 0 else ctl(a), a, None if i == n - 1 else ctl(a)] for i, a in enumerate(anchors)]
    targets = sorted([round(rng.choice([rng.uniform(0, n - 1), round(rng.uniform(0, n - 1) * 20) / 20]), 3)
                      for _ in range(rng.randint(0, 3))])
    zone = None
    if rng.random() < 0.5:
        a, b = sorted(round(rng.choice([rng.uniform(0, n - 1), round(rng.uniform(0, n - 1) * 20) / 20]), 3) for _ in range(2))
        zone = [a, b]
    return [wps, targets, zone]


def run(c):
    wps, targets, zone = c
    t = lambda p: None if p is None else Translation2d(*p)  # noqa: E731
    path = PathPlannerPath([Waypoint(t(a), t(b), t(d)) for a, b, d in wps], PathConstraints(3.0, 3.0, 9.0, 12.0), None,
                           GoalEndState(0.0, Rotation2d()), [RotationTarget(p, Rotation2d(p)) for p in targets], [],
                           [ConstraintsZone(zone[0], zone[1], PathConstraints(1.0, 1.5, 3.0, 5.0))] if zone else [], [])
    return [(p.position.x, p.position.y, p.waypointRelativePos, p.rotationTarget.waypointRelativePosition if p.rotationTarget else None,
             p.constraints.maxVelocityMps, p.maxV) for p in path.getAllPathPoints()]


def outcome(c):
    try:
        return run(c)
    except Exception as e:
        return repr(type(e))


def main():
    rng = random.Random(int(sys.argv[1]))
    cases = [case(rng) for _ in range(int(sys.argv[2]))]
    set_mutant_under_test('')
    originals = [outcome(c) for c in cases]
    for line in sys.stdin:
        name = line.split()[-1]
        set_mutant_under_test(name)
        found = [c for c, o in zip(cases, originals) if outcome(c) != o][:8]
        set_mutant_under_test('')
        print(('DIFFERS ' if found else 'same ') + name.split('ǁ')[-1], json.dumps(found))
        sys.stdout.flush()


main()
