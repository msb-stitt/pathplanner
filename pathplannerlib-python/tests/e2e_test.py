"""
Each scenario in e2e/scenarios run in the Python library and compared, record by record, with
the trace the Java library's ScenarioTraceTest wrote for it in e2e/traces. Numbers agree within
TOLERANCE in their own unit, or within the scenario's own "tolerance" where it gives one; strings,
booleans and nulls agree exactly.
"""
import pytest

from .e2e.runner import E2E, Runner, differences, load

TOLERANCE = 1e-9
SCENARIOS = sorted(p.stem for p in (E2E / 'scenarios').glob('*.json'))
MOTORS = load(E2E / 'traces' / 'motors.json')


@pytest.mark.parametrize('name', SCENARIOS)
def test_scenario_matches_java(monkeypatch, name):
    scenario = load(E2E / 'scenarios' / f'{name}.json')
    expected = load(E2E / 'traces' / f'{name}.json')
    actual = Runner(scenario, MOTORS).run(monkeypatch)
    tolerance = scenario.get('tolerance', TOLERANCE)
    for where, difference in differences(expected, actual):
        assert difference <= tolerance, f'{name}: {where} differs from Java by {difference}'
