"""Simulated 2D LiDAR: casts rays from the robot and returns the distance to the first hit."""
import numpy as np


class Lidar:
    def __init__(self, n_rays=180, max_range=6.0, noise_std=0.02, rng=None):
        self.n_rays, self.max_range, self.noise_std = n_rays, max_range, noise_std
        self.rel_angles = np.linspace(-np.pi, np.pi, n_rays, endpoint=False)  # full 360 deg
        self.rng = rng if rng is not None else np.random.default_rng(0)

    def scan(self, pose, warehouse, t, sense_dynamic=True):
        """Return one range per ray. A value == max_range means 'nothing hit'."""
        ox, oy, yaw = pose
        ang = yaw + self.rel_angles
        dx, dy = np.cos(ang), np.sin(ang)
        ranges = np.full(self.n_rays, self.max_range)

        # Ray vs rectangle (slab method): find where the ray enters the box
        dxs = np.where(np.abs(dx) < 1e-12, 1e-12, dx)
        dys = np.where(np.abs(dy) < 1e-12, 1e-12, dy)
        for x0, y0, x1, y1 in warehouse.static_rects:
            tx1, tx2 = (x0 - ox) / dxs, (x1 - ox) / dxs
            ty1, ty2 = (y0 - oy) / dys, (y1 - oy) / dys
            t_in = np.maximum(np.minimum(tx1, tx2), np.minimum(ty1, ty2))
            t_out = np.minimum(np.maximum(tx1, tx2), np.maximum(ty1, ty2))
            hit = (t_out >= t_in) & (t_in > 0)
            ranges = np.where(hit, np.minimum(ranges, t_in), ranges)

        # Ray vs circle: solve |o + s*d - c|^2 = r^2 for the smallest s > 0
        if sense_dynamic:
            for cx, cy, r in warehouse.circles(t):
                fx, fy = ox - cx, oy - cy
                b = 2 * (fx * dx + fy * dy)
                c = fx * fx + fy * fy - r * r
                disc = b * b - 4 * c
                s = (-b - np.sqrt(np.maximum(disc, 0))) / 2
                hit = (disc >= 0) & (s > 0)
                ranges = np.where(hit, np.minimum(ranges, s), ranges)

        hit_mask = ranges < self.max_range
        noisy = ranges + self.rng.normal(0, self.noise_std, self.n_rays)  # sensor noise
        return np.where(hit_mask, np.minimum(noisy, self.max_range), ranges)

    def hits_world(self, pose, ranges):
        """Convert real hits (range < max) to obstacle points (x, y) in the WORLD frame."""
        ox, oy, yaw = pose
        m = ranges < self.max_range - 1e-6
        ang = yaw + self.rel_angles[m]
        return np.column_stack((ox + ranges[m] * np.cos(ang), oy + ranges[m] * np.sin(ang)))

    def rays_world(self, pose, ranges):
        """End point of every ray (for drawing)."""
        ox, oy, yaw = pose
        ang = yaw + self.rel_angles
        return np.column_stack((ox + ranges * np.cos(ang), oy + ranges * np.sin(ang)))
