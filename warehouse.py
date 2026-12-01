"""Warehouse world: static walls/shelves (rectangles) + one dynamic obstacle (a walking person).

Coordinates: metres, x to the right, y up. Rectangles are (xmin, ymin, xmax, ymax).
"""
import numpy as np

WIDTH, HEIGHT = 20.0, 10.0


class Person:
    """Dynamic obstacle: a circle that appears at `spawn_time` and walks in a straight line."""

    def __init__(self, start, velocity, radius=0.3, spawn_time=10.0, stop_x=None):
        self.start = np.array(start, float)
        self.velocity = np.array(velocity, float)
        self.radius = radius
        self.spawn_time = spawn_time
        self.stop_x = stop_x  # person stands still once x reaches this value

    def position(self, t):
        if t < self.spawn_time:
            return None  # has not entered the warehouse yet
        p = self.start + self.velocity * (t - self.spawn_time)
        if self.stop_x is not None and p[0] < self.stop_x:
            p[0] = self.stop_x
        return p


class Warehouse:
    def __init__(self, person_spawn_time=10.0, person_y=2.0, with_person=True):
        w, h, th = WIDTH, HEIGHT, 0.2
        self.width, self.height = w, h
        self.walls = [(0, -th, w, 0), (0, h, w, h + th), (-th, 0, 0, h), (w, 0, w + th, h)]
        # Two shelf rows, each split by a 2 m cross-aisle (x = 9..11)
        self.shelves = []
        for y0, y1 in [(4.0, 5.0), (7.4, 8.4)]:
            self.shelves += [(3.0, y0, 9.0, y1), (11.0, y0, 17.0, y1)]
        self.static_rects = self.walls + self.shelves
        self.people = []
        if with_person:
            self.people.append(Person(start=(15.0, person_y), velocity=(-0.3, 0.0),
                                      spawn_time=person_spawn_time, stop_x=6.0))

    def circles(self, t):
        """Active dynamic obstacles at time t as [(x, y, r), ...]."""
        out = []
        for p in self.people:
            pos = p.position(t)
            if pos is not None:
                out.append((pos[0], pos[1], p.radius))
        return out

    def collides(self, x, y, r, t):
        """GROUND-TRUTH collision test for a circular robot (independent of the LiDAR)."""
        for x0, y0, x1, y1 in self.static_rects:
            cx, cy = min(max(x, x0), x1), min(max(y, y0), y1)  # closest point on the rectangle
            if np.hypot(x - cx, y - cy) < r:
                return True
        return any(np.hypot(x - cx, y - cy) < r + cr for cx, cy, cr in self.circles(t))

    def person_clearance(self, x, y, r, t):
        """Gap between robot surface and nearest person surface (inf if nobody is there)."""
        gaps = [np.hypot(x - cx, y - cy) - r - cr for cx, cy, cr in self.circles(t)]
        return min(gaps) if gaps else np.inf
