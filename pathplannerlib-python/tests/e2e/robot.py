"""
A first-order robot for the end-to-end tests, the same as the Java tests' FirstOrderRobot.

Each step, each commanded velocity is approached through a first-order lag with time constant
tau, its change capped by an acceleration limit, and the pose is integrated from the new
velocities. A swerve robot takes robot-relative x, y and angular velocities and holds field
velocities; a differential robot takes forward and angular velocities. The arithmetic is in the
same order as the Java copy's, so both give the same numbers.
"""
import math

from wpimath import ChassisVelocities, Pose2d, Rotation2d


def _approach(current: float, target: float, dt: float, tau: float, limit: float) -> float:
    change = (target - current) * dt / tau
    most = limit * dt
    if change > most:
        change = most
    elif change < -most:
        change = -most
    return current + change


class FirstOrderRobot:
    def __init__(self, spec: dict):
        self.holonomic = spec['drive'] == 'swerve'
        self.tau = float(spec.get('tau', 0.1))
        self.max_accel = float(spec.get('maxAccel', 8.0))
        self.max_angular_accel = float(spec.get('maxAngularAccel', 16.0))
        start = spec.get('start', [0.0, 0.0, 0.0])
        self.x, self.y, self.theta = (float(v) for v in start)
        # Field-relative for swerve; vx forward and vy zero for differential.
        self.vx = 0.0
        self.vy = 0.0
        self.omega = 0.0
        self.command = [0.0, 0.0, 0.0]
        self.feedforwards = None
        self.resets = 0

    def pose(self) -> Pose2d:
        return Pose2d(self.x, self.y, Rotation2d(self.theta))

    def reset_pose(self, pose: Pose2d) -> None:
        self.x = pose.x
        self.y = pose.y
        self.theta = pose.rotation().radians()
        self.resets += 1

    def robot_relative_speeds(self) -> ChassisVelocities:
        if not self.holonomic:
            return ChassisVelocities(self.vx, 0.0, self.omega)
        c = math.cos(self.theta)
        s = math.sin(self.theta)
        return ChassisVelocities(self.vx * c + self.vy * s, -self.vx * s + self.vy * c, self.omega)

    def output(self, speeds: ChassisVelocities, feedforwards=None) -> None:
        self.command = [speeds.vx, speeds.vy, speeds.omega]
        self.feedforwards = feedforwards

    def step(self, dt: float) -> None:
        vx, vy, omega = self.command
        if self.holonomic:
            c = math.cos(self.theta)
            s = math.sin(self.theta)
            target_x = vx * c - vy * s
            target_y = vx * s + vy * c
            self.vx = _approach(self.vx, target_x, dt, self.tau, self.max_accel)
            self.vy = _approach(self.vy, target_y, dt, self.tau, self.max_accel)
        else:
            self.vx = _approach(self.vx, vx, dt, self.tau, self.max_accel)
        self.omega = _approach(self.omega, omega, dt, self.tau, self.max_angular_accel)
        if self.holonomic:
            self.x += self.vx * dt
            self.y += self.vy * dt
        else:
            self.x += self.vx * math.cos(self.theta) * dt
            self.y += self.vx * math.sin(self.theta) * dt
        self.theta += self.omega * dt
