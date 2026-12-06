"""Pan mount model: a stepper-driven pointer with real limits.

The controller is proportional on angle error plus a feed-forward of the target's own
angular rate, then clipped by the motor's max speed and max acceleration - the same
limits a NEMA 17 + TMC2209 will have. The pointer is "on target" when the error is
inside half the beam width (the camera crosshair / pointer spot).
"""
import math


class PanMount:
    def __init__(self, max_rate=120.0, max_accel=720.0, kp=6.0, beam_deg=4.0,
                 limit_deg=75.0, steps_per_deg=None):
        self.angle = 0.0        # deg, 0 = straight ahead, + right
        self.rate = 0.0         # deg/s
        self.max_rate = max_rate
        self.max_accel = max_accel
        self.kp = kp
        self.beam_deg = beam_deg
        self.limit = limit_deg
        # 200 steps/rev * 16 microsteps * 3:1 printed gear -> 26.7 steps per degree
        self.steps_per_deg = steps_per_deg or 200 * 16 * 3 / 360.0
        self.cmd_angle = 0.0
        self.error = 0.0

    def step(self, target_deg, target_rate, dt):
        target_deg = max(-self.limit, min(self.limit, target_deg))
        self.cmd_angle = target_deg
        err = target_deg - self.angle
        want = self.kp * err + target_rate
        want = max(-self.max_rate, min(self.max_rate, want))
        dv = want - self.rate
        lim = self.max_accel * dt
        dv = max(-lim, min(lim, dv))
        self.rate += dv
        self.angle += self.rate * dt
        if abs(self.angle) > self.limit:
            self.angle = math.copysign(self.limit, self.angle)
            self.rate = 0.0
        self.error = target_deg - self.angle
        return self.angle

    def on_target(self):
        return abs(self.error) <= self.beam_deg / 2

    def steps(self):
        """What the stepper driver would be told: absolute microstep position."""
        return round(self.angle * self.steps_per_deg)
