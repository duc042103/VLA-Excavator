"""Simulation only. Piecewise linear calibration and first order actuator lag."""
from bisect import bisect_right
from math import expm1, isfinite


class Response:
    def __init__(self, points, lag_s):
        self.u, self.speed = zip(*points)
        if (not all(map(isfinite, (*self.u, *self.speed, lag_s))) or lag_s < 0
                or self.u[0] != -1 or self.u[-1] != 1
                or any(a >= b for a, b in zip(self.u, self.u[1:]))
                or 0 not in self.u or self.speed[self.u.index(0)] != 0):
            raise ValueError('Expected ordered [-1,1] calibration with neutral (0,0)')
        self.lag = lag_s
        self.value = 0.0

    def step(self, u, dt):
        if not -1 <= u <= 1 or not isfinite(dt) or dt <= 0:
            raise ValueError('Invalid command or simulation step')
        i = min(bisect_right(self.u, u), len(self.u)-1)
        w = (u - self.u[i-1]) / (self.u[i] - self.u[i-1])
        target = (1-w) * self.speed[i-1] + w * self.speed[i]
        alpha = -expm1(-dt/self.lag) if self.lag else 1.0
        self.value += alpha * (target - self.value)
        return self.value


class SimArm:
    """Invoke once per physics tick from the simulation adapter."""
    channels = ('slew', 'boom', 'arm', 'tool')

    def __init__(self, profile):
        self.axes = {k: Response(**profile[k]) for k in self.channels}
        self.timeout = profile['timeout_ms'] * 1_000_000
        if not 0 < self.timeout <= 1_000_000_000:
            raise ValueError('Invalid command timeout')

    def step(self, msg, age_ns, dt):
        values = [getattr(msg, k) for k in self.channels] if msg is not None else []
        if (msg is None or not msg.enabled or not 0 <= age_ns < self.timeout
                or not all(-1 <= u <= 1 for u in values)):
            for axis in self.axes.values():
                axis.value = 0.0
            return (0.0,) * 4
        return tuple(axis.step(u, dt) for axis, u in zip(self.axes.values(), values))
