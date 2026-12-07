"""Status: illustrative. Probe: hand-made edge cases for named generator mutants, by swerve_probe's compare."""
import json, math, sys
src = open(__import__('os').path.join(__import__('os').path.dirname(__file__), 'swerve_probe.py')).read().rsplit('\nmain()', 1)[0]
exec(src)
from wpimath import ChassisVelocities as CV
cfg = CONFIGS['features']
ok = []
for w in (0.5, 1.0, 2.0, 0.25, 4.0):
    for v in (1.0, 0.5, 2.0):
        c = CV(v + w * 0.273, -w * 0.273, w)
        s = cfg.toSwerveModuleStates(c)
        ok.append((s[0].velocity == v and s[0].angle.radians() == 0.0, v, w))
print([o for o in ok if o[0]][:5])
cases = []
for good, v, w in ok:
    if good:
        start = [[v, 0.0]] * 4
        cases.append(('features', 10.0, 12.0, None, [], CV(v + w * 0.273, -w * 0.273, w), start))
        cases.append(('features', 10.0, 12.0, None, [], CV(-v - w * 0.273, w * 0.273, -w), [[-v, 0.0]] * 4))
# A turn of exactly one step: a stopped module steering 0.5 rad at 25 rad/s over 0.02 s
for a in (0.5, 0.25, 0.125, 1.0):
    steer = a / 0.02
    cases.append(('features', steer, 12.0, None, [], CV(math.cos(a), math.sin(a), 0.0), [[0.0, 0.0]] * 4))
    print(a, steer * 0.02 == a, math.atan2(math.sin(a), math.cos(a)) == a)
for line in sys.stdin:
    name = line.split()[-1]
    d, where = compare(name, cases)
    print(f'{d:.3g}', name.split('ǁ')[-1], json.dumps(where) if d > 1e-9 else '')
