"""
Status: illustrative.

Probe: for each planner mutant named on stdin, whether its paths differ from the original's over
random grids, starts, goals and dynamic obstacles, and the first case that differs. The planning
thread is not started; its request handling is run in a loop here instead.
Run from pathplannerlib-python with mutmut's mutants/ copy first on the path.
"""
import json
import pathlib
import random
import sys
import tempfile
import types

sys.path.insert(0, 'mutants')
from mutmut.mutation.trampoline import set_mutant_under_test  # noqa: E402
from wpimath import Translation2d  # noqa: E402
import pathplannerlib.pathfinders as pf  # noqa: E402

DEPLOY = pathlib.Path(tempfile.mkdtemp())
(DEPLOY / 'pathplanner').mkdir()
pf.get_deploy_directory = lambda: str(DEPLOY)
pf.Thread = lambda target, daemon: types.SimpleNamespace(start=lambda: None)


def settle(p):
    for _ in range(60):
        reset, minor, major = p._requestReset, p._requestMinor, p._requestMajor
        start, real_start = p._requestStart, p._requestRealStartPos
        goal, real_goal = p._requestGoal, p._requestRealGoalPos
        obstacles = set(p._requestObstacles)
        if reset:
            p._requestReset = False
        if minor:
            p._requestMinor = False
        elif major and (p._eps - 0.5) <= 1.0:
            p._requestMajor = False
        if not (reset or minor or major):
            return
        p._doWork(reset, minor, major, start, goal, real_start, real_goal, obstacles)


def snapshot(p):
    waypoints = [(w.anchor.x, w.anchor.y,
                  None if w.prevControl is None else (w.prevControl.x, w.prevControl.y),
                  None if w.nextControl is None else (w.nextControl.x, w.nextControl.y))
                 for w in p._currentWaypoints]
    return [(g.x, g.y) for g in p._currentPathFull], waypoints, p._newPathAvailable


PROJECTS = pathlib.Path('tests/e2e/projects')
GRIDS = {p: (PROJECTS / p / 'src/main/deploy/pathplanner/navgrid.json').read_text()
         for p in ('pathfind', 'pathfind_diagonal', 'pathfind_coarse', 'pathfind_edge', 'pathfind_ragged')}


def run(case):
    project, steps = case
    (DEPLOY / 'pathplanner' / 'navgrid.json').write_text(GRIDS[project])
    p = pf.LocalADStar()
    out = []
    for kind, a, b in steps:
        if kind == 'start':
            p.setStartPosition(Translation2d(a, b))
        elif kind == 'goal':
            p.setGoalPosition(Translation2d(a, b))
        else:
            p.setDynamicObstacles([(Translation2d(*o[0]), Translation2d(*o[1])) for o in a], Translation2d(*b))
        settle(p)
        out.append(snapshot(p))
    return out


def case(rng):
    project = rng.choice(list(GRIDS))
    point = lambda: (round(rng.uniform(-0.5, 8.5), 2), round(rng.uniform(-0.5, 4.5), 2))
    steps = [('start', *point()), ('goal', *point())]
    for _ in range(rng.randint(0, 3)):
        kind = rng.choice(['start', 'goal', 'obstacles'])
        if kind == 'obstacles':
            obs = [(point(), point()) for _ in range(rng.randint(0, 2))]
            steps.append(('obstacles', obs, point()))
        else:
            steps.append((kind, *point()))
    return project, steps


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
        found = None
        for c, o in zip(cases, originals):
            if outcome(c) != o:
                found = c
                break
        set_mutant_under_test('')
        print('DIFFERS' if found else 'same', name.split('ǁ')[-1] if 'ǁ' in name else name, json.dumps(found) if found else '')
        sys.stdout.flush()


main()
