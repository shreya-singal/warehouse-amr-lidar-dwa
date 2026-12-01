"""Differential-drive robot. State = [x, y, yaw, v, omega] (same state layout as upstream DWA)."""
import math
import numpy as np


class Robot:
    RADIUS = 0.30  # true physical radius [m] -> used for ground-truth collision checks

    def __init__(self, x, y, yaw=0.0):
        self.state = np.array([x, y, yaw, 0.0, 0.0])
        self.path_length = 0.0

    @property
    def pose(self):
        return self.state[0], self.state[1], self.state[2]

    @property
    def xy(self):
        return self.state[0], self.state[1]

    def step(self, u, dt):
        """Apply command u = [v (m/s), omega (rad/s)] for dt seconds (unicycle model)."""
        x0, y0 = self.xy
        s = self.state
        s[2] += u[1] * dt
        s[0] += u[0] * math.cos(s[2]) * dt
        s[1] += u[0] * math.sin(s[2]) * dt
        s[3], s[4] = u[0], u[1]
        self.path_length += math.hypot(s[0] - x0, s[1] - y0)
