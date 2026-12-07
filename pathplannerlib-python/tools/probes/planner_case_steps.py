"""Status: illustrative. Probe: appends planner probe cases, read from stdin as its DIFFERS lines, to the pathfind_replans scenario of each case's grid."""
import json, sys
SCEN = {'pathfind': 'pathfind_replans', 'pathfind_edge': 'pathfind_replans_edge', 'pathfind_ragged': 'pathfind_replans_ragged',
        'pathfind_diagonal': 'pathfind_replans_diagonal', 'pathfind_coarse': 'pathfind_replans_coarse'}
F = [{"op": "field", "target": "pathfinder", "name": "currentPathFull", "py": "_currentPathFull", "record": True},
     {"op": "field", "target": "pathfinder", "name": "currentWaypoints", "py": "_currentWaypoints", "record": True},
     {"op": "field", "target": "pathfinder", "name": "newPathAvailable", "py": "_newPathAvailable", "record": True}]
def call(m, *args): return {"op": "call", "target": "pathfinder", "method": m, "args": list(args)}
for line in sys.stdin:
    if not line.startswith('DIFFERS'): continue
    project, steps = json.loads(line.split(' ', 2)[2])
    out = [{"op": "pathfinder"}]
    for kind, a, b in steps:
        if kind == 'start': out.append(call('setStartPosition', {"translation": [a, b]}))
        elif kind == 'goal': out.append(call('setGoalPosition', {"translation": [a, b]}))
        else: out.append(call('setDynamicObstacles', {"list": [{"pair": [o[0], o[1]]} for o in a]}, {"translation": list(b)}))
        out += [{"op": "settle"}] + F
    p = f'tests/e2e/scenarios/{SCEN[project]}.json'; d = json.load(open(p)); d['steps'] += out
    open(p, 'w').write(json.dumps(d, indent=2) + '\n'); print(SCEN[project], len(out))
