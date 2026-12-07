"""Status: illustrative. Probe: each record of the scenario named by SCENARIO that parts from Java's by more than 1e-9."""
import json, math, os
from tests.e2e.runner import E2E, Runner, load
def flat(v):
    if isinstance(v, (list, tuple)):
        for x in v: yield from flat(x)
    elif isinstance(v, (int, float)) and not isinstance(v, bool):
        yield float(v)
def test_records(monkeypatch):
    name = os.environ['SCENARIO']
    py = json.loads(json.dumps(Runner(load(E2E / 'scenarios' / f'{name}.json'), load(E2E / 'traces' / 'motors.json')).run(monkeypatch)))
    java = load(E2E / 'traces' / f'{name}.json')
    for i, ((l, x), (_, y)) in enumerate(zip(py, java)):
        d = max([abs(a - b) for a, b in zip(flat(x), flat(y)) if math.isfinite(a) and math.isfinite(b)] or [0])
        if d > 1e-9: print('REC', i, l, f'{d:.2g}')
