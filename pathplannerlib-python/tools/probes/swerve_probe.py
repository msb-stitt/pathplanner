"""
Status: illustrative.

Probe: for each setpoint-generator mutant named on stdin, the largest difference from the
original's setpoints over random and edge-case inputs, and the input that gave it.
Run from pathplannerlib-python with mutmut's mutants/ copy first on the path.
"""
import json
import math
import random
import sys

sys.path.insert(0, 'mutants')
from mutmut.mutation.trampoline import set_mutant_under_test  # noqa: E402
from wpimath import ChassisVelocities, DCMotor, Rotation2d, SwerveModuleVelocity, Translation2d  # noqa: E402
from pathplannerlib.config import ModuleConfig, RobotConfig  # noqa: E402
from pathplannerlib.path import PathConstraints  # noqa: E402
from pathplannerlib.util import DriveFeedforwards  # noqa: E402
from pathplannerlib.util.swerve import SwerveSetpoint, SwerveSetpointGenerator  # noqa: E402

import os
import wpilib
import pathplannerlib.config as ppconfig

PROJECTS = os.path.abspath('tests/e2e/projects')


def config(kind):
    """The robot config of the project named kind, from its settings.json."""
    ppconfig.get_deploy_directory = lambda: os.path.join(PROJECTS, kind, 'src', 'main', 'deploy')
    return RobotConfig.fromGUISettings()


CONFIGS = {k: config(k) for k in ('features', 'differential', 'motor_CIM', 'slow', 'cim_limit')}


def command(rng, top):
    pick = rng.random()
    if pick < 0.1:
        return ChassisVelocities()
    if pick < 0.2:
        tiny = rng.choice([1.5e-6, -1.5e-6, 0.5e-6, -0.5e-6, 1e-6, -1e-6])
        return ChassisVelocities(*rng.choice([(tiny, 0, 0), (0, tiny, 0), (0, 0, tiny)]))
    if pick < 0.3:  # FL module stopped: v = (vx - w*y, vy + w*x) = 0
        w = rng.uniform(-3, 3)
        return ChassisVelocities(w * 0.273, -w * 0.273, w)
    if pick < 0.4:
        return ChassisVelocities(rng.uniform(-2, 2) * top, rng.uniform(-2, 2) * top, rng.uniform(-12, 12))
    return ChassisVelocities(rng.uniform(-1, 1) * top, rng.uniform(-1, 1) * top, rng.uniform(-6, 6))


def flat(setpoint):
    out = [setpoint.robot_relative_speeds.vx, setpoint.robot_relative_speeds.vy, setpoint.robot_relative_speeds.omega]
    for s in setpoint.module_states:
        out += [s.velocity, s.angle.cos(), s.angle.sin()]
    ff = setpoint.feedforwards
    for xs in (ff.accelerationsMPS, ff.forcesNewtons, ff.torqueCurrentsAmps, ff.robotRelativeForcesXNewtons,
               ff.robotRelativeForcesYNewtons):
        out += list(xs)
    return out


def case(rng):
    kind = rng.choice(list(CONFIGS))
    cfg = CONFIGS[kind]
    gen = rng.choice([math.tau, 10.0, 1.0, 100.0])
    voltage = rng.choice([12.0, math.nan, 5.0, 13.0, 7.0, 11.0])
    constraints = rng.choice([None, PathConstraints(2.0, 2.0, 3.0, 4.0), PathConstraints(10.0, 20.0, 20.0, 40.0)])
    history = [(command(rng, cfg.moduleConfig.maxDriveVelocityMPS), rng.randint(1, 60)) for _ in range(rng.randint(0, 3))]
    final = command(rng, cfg.moduleConfig.maxDriveVelocityMPS)
    if rng.random() < 0.2 and history:  # reverse the last command
        last = history[-1][0]
        final = ChassisVelocities(-last.vx, -last.vy, -last.omega)
    start = None
    if rng.random() < 0.6:
        n = CONFIGS[kind].numModules
        top = CONFIGS[kind].moduleConfig.maxDriveVelocityMPS
        def module():
            v = rng.choice([0.0, 1e-6, -1e-6, 1.0, -1.0, rng.uniform(-top, top)])
            a = 0.0 if kind == 'differential' else rng.choice([0.0, math.pi / 2, -math.pi / 2, math.pi, -0.5, rng.uniform(-math.pi, math.pi)])
            return [v, a]
        same = module()
        start = [same if rng.random() < 0.5 else module() for _ in range(n)]
        if rng.random() < 0.3:
            start[-1] = [0.0, start[-1][1]]
    return kind, gen, voltage, constraints, history, final, start


def run(steer, kind, voltage, constraints, history, final, start=None):
    # A fresh config each run: WPILib's kinematics keep each module's last heading
    cfg = config(kind)
    gen = SwerveSetpointGenerator(cfg, steer)
    n = cfg.numModules
    if start:
        modules = [SwerveModuleVelocity(v, Rotation2d(a)) for v, a in start]
        sp = SwerveSetpoint(cfg.toChassisSpeeds(modules), modules, DriveFeedforwards.zeros(n))
    else:
        sp = SwerveSetpoint(ChassisVelocities(), [SwerveModuleVelocity() for _ in range(n)], DriveFeedforwards.zeros(n))
    for c, steps in history:
        for _ in range(steps):
            sp = gen.generateSetpoint(sp, c, 0.02, voltage, constraints)
    return flat(gen.generateSetpoint(sp, final, 0.02, voltage, constraints))


def compare(name, cases):
    worst = (0.0, None)
    for c in cases:
        kind, gen, voltage, constraints, history, final, start = c
        cfg = CONFIGS[kind]
        set_mutant_under_test('')
        try:
            a = run(gen, kind, voltage, constraints, history, final, start)
        except Exception as e:
            a = repr(type(e))
        set_mutant_under_test(name)
        try:
            b = run(gen, kind, voltage, constraints, history, final, start)
        except Exception as e:
            b = repr(type(e))
        set_mutant_under_test('')
        if isinstance(a, str) or isinstance(b, str) or len(a) != len(b):
            d = math.inf if a != b else 0.0
        else:
            d = max((abs(x - y) if math.isfinite(x) and math.isfinite(y) else (0.0 if (x == y or (math.isnan(x) and math.isnan(y))) else math.inf))
                    for x, y in zip(a, b))
        if d > worst[0]:
            commands = [[h[0].vx, h[0].vy, h[0].omega, h[1] * 0.02] for h in history] + [[final.vx, final.vy, final.omega, 0.02]]
            step = {'op': 'setpoint', 'maxSteer': gen, 'commands': commands}
            if start:
                step['startModules'] = start
            if not (isinstance(voltage, float) and voltage == 12.0):
                step['voltage'] = 'NaN' if math.isnan(voltage) else voltage
            if constraints is not None:
                step['constraints'] = [constraints.maxVelocityMps, constraints.maxAccelerationMpsSq, constraints.maxAngularVelocityRps, constraints.maxAngularAccelerationRpsSq, 12.0, False]
            worst = (d, (kind, step))
    return worst


def main():
    rng = random.Random(int(sys.argv[1]) if len(sys.argv) > 1 else 1)
    count = int(sys.argv[2]) if len(sys.argv) > 2 else 400
    cases = [case(rng) for _ in range(count)]
    for line in sys.stdin:
        name = line.split()[-1]
        d, where = compare(name, cases)
        print(f'{d:.3g}', name.split('ǁ')[-1], json.dumps(where) if d > 1e-9 else '')
        sys.stdout.flush()


main()
