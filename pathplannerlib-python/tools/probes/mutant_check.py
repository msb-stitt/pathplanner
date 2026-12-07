"""Status: illustrative. Probe: a scenario run in Python under one mutmut mutant, and its largest difference from Java's trace."""
import sys
sys.path.insert(0, 'mutants')
import json, math, os
from mutmut.mutation.trampoline import set_mutant_under_test
from tests.e2e.runner import E2E, Runner, load

def flat(v):
    if isinstance(v, (list, tuple)):
        for x in v: yield from flat(x)
    elif isinstance(v, (int, float)) and not isinstance(v, bool):
        yield float(v)
    else:
        yield v

def test_mutant(monkeypatch):
    name = os.environ['SCENARIO']
    set_mutant_under_test(os.environ.get('MUTANT', ''))
    try:
        py = json.loads(json.dumps(Runner(load(E2E / 'scenarios' / f'{name}.json'), load(E2E / 'traces' / 'motors.json')).run(monkeypatch)))
    finally:
        set_mutant_under_test('')
    java = load(E2E / 'traces' / f'{name}.json')
    worst = (0.0, None)
    if len(py) != len(java):
        worst = (math.inf, 'length')
    for i, ((l, x), (_, y)) in enumerate(zip(py, java)):
        for a, b in zip(flat(x), flat(y)):
            if isinstance(a, float) and isinstance(b, float):
                d = abs(a - b) if math.isfinite(a) and math.isfinite(b) else (0.0 if a == b else math.inf)
            else:
                d = 0.0 if a == b else math.inf
            if d > worst[0]:
                worst = (d, (i, l))
    print('MUTANTDIFF', os.environ.get('MUTANT', ''), worst)
