"""
Status: illustrative.

Probe: writes the trajectory probe's DIFFERS cases, read from stdin, up to two per mutant, as
<robot>_trajectory_random scenarios; with --append, after the cases a scenario already holds.
"""
import json
import os
import sys

DRIVE = {'features': 'swerve', 'differential': 'differential', 'cim_limit': 'swerve', 'slow': 'swerve'}
CON = {"constraints": [3.0, 3.0, 9.0, 12.0, 12.0, False]}
tr = lambda p: None if p is None else {"translation": p}  # noqa: E731
scenarios = {}


def start(robot):
    """The steps a robot's scenario starts from: its own, with --append, where it has any."""
    path = f'tests/e2e/scenarios/{robot}_trajectory_random.json'
    if '--append' in sys.argv and os.path.exists(path):
        return json.load(open(path))['steps']
    return [{"op": "config"}]


for line in sys.stdin:
    if not line.startswith('DIFFERS'):
        continue
    for c in json.loads(line.split(' ', 2)[2])[:2]:
        wps, targets, zone, point, markers, endV, rot, speeds, robot, reversed_ = c
        steps = scenarios.setdefault(robot, start(robot))
        if any(s.get('case') == c for s in steps):
            continue
        k = sum(1 for s in steps if s['op'] == 'trajectory')
        refs, rots, zones, points, marks = [], [], [], [], []
        for i, (a, b, d) in enumerate(wps):
            steps.append({"op": "new", "class": "Waypoint", "args": [tr(a), tr(b), tr(d)], "as": f"w{k}.{i}", "record": False}); refs.append({"ref": f"w{k}.{i}"})
        for i, p in enumerate(targets):
            steps.append({"op": "new", "class": "RotationTarget", "args": [p, {"rotation": p}], "as": f"r{k}.{i}", "record": False}); rots.append({"ref": f"r{k}.{i}"})
        if zone:
            steps.append({"op": "new", "class": "ConstraintsZone", "args": [zone[0], zone[1], {"constraints": [1.0, 1.5, 3.0, 5.0, 12.0, False]}], "as": f"z{k}", "record": False}); zones.append({"ref": f"z{k}"})
        if point:
            off = {"rotation": point[2] * 3.141592653589793 / 180}
            steps.append({"op": "new", "class": "PointTowardsZone", "args": ["pz", {"translation": [3.0, 5.0]}, off, point[0], point[1]],
                          "pyArgs": ["pz", {"translation": [3.0, 5.0]}, point[0], point[1], off], "as": f"pz{k}", "record": False}); points.append({"ref": f"pz{k}"})
        for i, (a, b) in enumerate(markers):
            steps.append({"op": "new", "class": "EventMarker", "args": [f"m{i}", a, b], "as": f"m{k}.{i}", "record": False}); marks.append({"ref": f"m{k}.{i}"})
        goal = {"goal": [endV, rot]}
        steps.append({"op": "new", "class": "PathPlannerPath",
                      "args": [{"list": refs}, {"list": rots}, {"list": points}, {"list": zones}, {"list": marks}, CON, None, goal, reversed_],
                      "pyArgs": [{"list": refs}, CON, None, goal, {"list": rots}, {"list": points}, {"list": zones}, {"list": marks}, reversed_],
                      "as": f"p{k}", "record": False, "case": c})
        steps.append({"op": "trajectory", "path": f"p{k}", "start": speeds, "rotation": rot / 2, "full": True, "as": f"t{k}"})
        steps.append({"op": "call", "target": f"t{k}", "method": "getEvents"})
for robot, steps in scenarios.items():
    for s in steps:
        s.pop('case', None)
    d = {"project": f"pathplannerlib-python/tests/e2e/projects/{robot}", "robot": {"drive": DRIVE[robot]}, "steps": steps}
    open(f'tests/e2e/scenarios/{robot}_trajectory_random.json', 'w').write(json.dumps(d, indent=2) + '\n')
    print(robot, sum(1 for s in steps if s['op'] == 'trajectory'))
