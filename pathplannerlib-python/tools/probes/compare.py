"""Status: illustrative. Prints Java's and Python's records side by side from a scenario, from the first that differs."""
import json, sys, math
sys.path.insert(0, '.')
from tests.e2e.runner import Runner, E2E, load, differences
name = sys.argv[1]; label = sys.argv[2] if len(sys.argv) > 2 else None
class MP:
    def setattr(self, obj, n, v): setattr(obj, n, v)
java = load(E2E/'traces'/f'{name}.json')
py = Runner(load(E2E/'scenarios'/f'{name}.json'), load(E2E/'traces'/'motors.json')).run(MP())
for i, (j, p) in enumerate(zip(java, py)):
    bad = [d for d in differences([j], [p]) if d[1] > 1e-9]
    if bad:
        print('record', i, j[0], '|', bad[0])
        print('  java  ', json.dumps(j[1])[:1500]); print('  python', json.dumps(p[1])[:1500]); break
else:
    print('lengths', len(java), len(py))
