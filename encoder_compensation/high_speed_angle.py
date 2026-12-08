"""Causal AS5600 estimator, calibrated against timestamped PD42S1 readings."""
import math
from composite_angle import angle


def wrap(degrees):
    return (degrees + 180) % 360 - 180


class Estimator:
    def __init__(self, calibration):
        self.model = calibration
        self.previous = None
        self.anchor = None
        self.direction = None
        self.velocity = 0.0
        self.time = None
        self.base = None

    def update(self, raw, midpoint_s):
        """Consume one valid AS5600 sample using its monotonic transaction midpoint."""
        dt = None if self.time is None else midpoint_s - self.time
        if dt is not None and dt <= 0:
            raise ValueError("Sample timestamps must increase")
        if dt is None or dt > .02:
            self.anchor = raw
            self.velocity = 0.0
            self.direction = None
        else:
            delta = (raw - self.previous + 2048) % 4096 - 2048
            speed = delta * (360 / 4096) * self.model['base']['sign'] / dt
            self.velocity += -math.expm1(-dt / .006) * (speed - self.velocity)
        change = (raw - self.anchor + 2048) % 4096 - 2048
        if abs(change) >= 2:
            self.direction = 1 if change * self.model['base']['sign'] > 0 else -1
            self.anchor = raw
        self.previous, self.time = raw, midpoint_s
        self.base = None if self.direction is None else angle(raw, 'forward' if self.direction > 0 else 'reverse', self.model['base'])

    def features(self):
        p = self.previous * math.tau / 4096
        return dict(offset=1., velocity=self.velocity, direction=self.direction,
                    sin_phase=math.sin(p), cos_phase=math.cos(p))

    def estimate(self, at_s):
        """Return motor-coordinate phase after the I²C reply, or None while initializing."""
        if self.base is None or not 0 <= at_s-self.time <= .02:
            return None
        adjust = sum(self.features()[k] * v for k, v in self.model['terms'].items())
        return (self.base + self.velocity * (at_s-self.time) + adjust) % 360
