"""
Status: illustrative.

Probe: writes path_probe's DIFFERS cases, read from stdin, up to two per mutant, as the
features_path_random scenario: each path built from its waypoints, rotation targets and constraint
zone, and its points recorded. Run from pathplannerlib-python.
"""
import json
import sys

CON = {"constraints": [3.0, 3.0, 9.0, 12.0, 12.0, False]}
tr = lambda p: None if p is None else {"translation": p}  # noqa: E731
cases = []
for line in sys.stdin:
    if line.startswith('DIFFERS'):
        for c in json.loads(line.split(' ', 2)[2])[:2]:
            if c not in cases:
                cases.append(c)
steps = [{"op": "config"}]
for k, (wps, targets, zone) in enumerate(cases):
    refs, rots, zones = [], [], []
    for i, (a, b, d) in enumerate(wps):
        steps.append({"op": "new", "class": "Waypoint", "args": [tr(a), tr(b), tr(d)], "as": f"w{k}.{i}", "record": False})
        refs.append({"ref": f"w{k}.{i}"})
    for i, p in enumerate(targets):
        steps.append({"op": "new", "class": "RotationTarget", "args": [p, {"rotation": p}], "as": f"r{k}.{i}", "record": False})
        rots.append({"ref": f"r{k}.{i}"})
    if zone:
        steps.append({"op": "new", "class": "ConstraintsZone", "args": [zone[0], zone[1], {"constraints": [1.0, 1.5, 3.0, 5.0, 12.0, False]}],
                      "as": f"z{k}", "record": False})
        zones.append({"ref": f"z{k}"})
    goal = {"goal": [0.0, 0.0]}
    steps.append({"op": "new", "class": "PathPlannerPath",
                  "args": [{"list": refs}, {"list": rots}, {"list": []}, {"list": zones}, {"list": []}, CON, None, goal, False],
                  "pyArgs": [{"list": refs}, CON, None, goal, {"list": rots}, {"list": []}, {"list": zones}, {"list": []}, False],
                  "as": f"p{k}", "record": False})
    steps.append({"op": "call", "target": f"p{k}", "method": "getAllPathPoints"})
d = {"project": "pathplannerlib-python/tests/e2e/projects/features", "robot": {"drive": "swerve"}, "steps": steps}
open('tests/e2e/scenarios/features_path_random.json', 'w').write(json.dumps(d, indent=2) + '\n')
print(len(cases), 'cases')
