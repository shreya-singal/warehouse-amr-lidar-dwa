"""Measured quantities reported in the README. Nothing here is estimated or assumed."""
import time
from dataclasses import dataclass, field


@dataclass
class Metrics:
    legs_total: int = 0
    legs_done: int = 0
    nav_time_s: float = 0.0            # simulated seconds
    path_length_m: float = 0.0
    collisions: int = 0                # distinct ground-truth collision events
    safety_stops: int = 0              # control cycles with no collision-free DWA trajectory
    control_cycles: int = 0            # = number of local (DWA) re-plans
    min_person_clearance_m: float = float("inf")
    dwa_ms: list = field(default_factory=list)    # wall-clock per DWA call
    scan_ms: list = field(default_factory=list)   # wall-clock per LiDAR scan
    _in_collision: bool = False

    def update_collision(self, colliding):
        if colliding and not self._in_collision:
            self.collisions += 1
        self._in_collision = colliding

    def summary(self):
        mean = lambda a: sum(a) / len(a) if a else 0.0
        return {
            "goal_completion": f"{self.legs_done}/{self.legs_total}",
            "success": self.legs_done == self.legs_total and self.collisions == 0,
            "nav_time_s": round(self.nav_time_s, 1),
            "path_length_m": round(self.path_length_m, 2),
            "collisions": self.collisions,
            "safety_stops": self.safety_stops,
            "dwa_replans": self.control_cycles,
            "min_person_clearance_m": (None if self.min_person_clearance_m == float("inf")
                                       else round(self.min_person_clearance_m, 2)),
            "mean_dwa_ms": round(mean(self.dwa_ms), 1),
            "mean_scan_ms": round(mean(self.scan_ms), 2),
        }


class Timer:
    def __enter__(self):
        self.t0 = time.perf_counter()
        return self

    def __exit__(self, *a):
        self.ms = (time.perf_counter() - self.t0) * 1000
