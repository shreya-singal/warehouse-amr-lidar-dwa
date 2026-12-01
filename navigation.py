"""Navigation = global A* route on the KNOWN static map + upstream DWA for live local avoidance.

The upstream DWA function (PythonRobotics) is used unmodified. Our contribution is feeding it
live LiDAR obstacle points (instead of its hard-coded list) and the waypoints from A*.
"""
import heapq
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "third_party"))
import dynamic_window_approach as dwa  # noqa: E402  (upstream PythonRobotics file, unmodified)

NO_OBSTACLE = np.array([[1e3, 1e3]])  # upstream DWA cannot take an empty obstacle array


def make_dwa_config():
    cfg = dwa.Config()
    cfg.robot_type = dwa.RobotType.circle
    cfg.robot_radius = 0.45          # planning radius = 0.30 body + 0.15 safety margin
    cfg.max_speed, cfg.min_speed = 0.8, 0.0   # no reversing
    cfg.max_accel = 1.0
    cfg.max_yaw_rate = math.radians(60)
    cfg.max_delta_yaw_rate = math.radians(120)
    cfg.v_resolution = 0.02
    cfg.yaw_rate_resolution = math.radians(2.0)
    cfg.predict_time = 4.0
    cfg.to_goal_cost_gain = 0.15
    cfg.obstacle_cost_gain = 1.0
    return cfg


class GlobalPlanner:
    """8-connected A* on an occupancy grid of the static map, with walls/shelves inflated."""

    def __init__(self, warehouse, res=0.25, inflate=0.6):
        self.res = res
        xs = np.arange(0, warehouse.width, res) + res / 2
        ys = np.arange(0, warehouse.height, res) + res / 2
        X, Y = np.meshgrid(xs, ys)
        self.blocked = np.zeros(X.shape, bool)
        for x0, y0, x1, y1 in warehouse.static_rects:
            dx = np.maximum(np.maximum(x0 - X, X - x1), 0)
            dy = np.maximum(np.maximum(y0 - Y, Y - y1), 0)
            self.blocked |= np.hypot(dx, dy) < inflate   # distance to rectangle < inflation

    def _cell(self, p):
        return int(p[0] / self.res), int(p[1] / self.res)

    def plan(self, start, goal):
        s, g = self._cell(start), self._cell(goal)
        h = lambda c: math.hypot(c[0] - g[0], c[1] - g[1])       # straight-line heuristic
        openq, came, cost = [(h(s), s)], {s: None}, {s: 0.0}
        rows, cols = self.blocked.shape
        while openq:
            _, cur = heapq.heappop(openq)
            if cur == g:
                break
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    n = (cur[0] + dx, cur[1] + dy)
                    if (dx == 0 and dy == 0) or not (0 <= n[0] < cols and 0 <= n[1] < rows):
                        continue
                    if self.blocked[n[1], n[0]]:
                        continue
                    c = cost[cur] + math.hypot(dx, dy)
                    if n not in cost or c < cost[n]:
                        cost[n], came[n] = c, cur
                        heapq.heappush(openq, (c + h(n), n))
        if g not in came:
            raise RuntimeError(f"No path from {start} to {goal}")
        path, c = [], g
        while c is not None:
            path.append(((c[0] + 0.5) * self.res, (c[1] + 0.5) * self.res))
            c = came[c]
        return path[::-1]


class Navigator:
    def __init__(self, warehouse, wp_spacing=10, wp_tol=1.2, goal_tol=0.4):
        self.cfg = make_dwa_config()
        self.planner = GlobalPlanner(warehouse)
        self.wp_spacing, self.wp_tol, self.goal_tol = wp_spacing, wp_tol, goal_tol
        self.waypoints, self.idx, self.goal = [], 0, None
        self.global_path = []

    def set_goal(self, start_xy, goal_xy):
        self.global_path = self.planner.plan(start_xy, goal_xy)
        self.waypoints = self.global_path[::self.wp_spacing][1:] + [tuple(goal_xy)]
        self.idx, self.goal = 0, np.array(goal_xy, float)

    def reached(self, xy):
        return math.hypot(xy[0] - self.goal[0], xy[1] - self.goal[1]) <= self.goal_tol

    def command(self, state, lidar_points, ranges=None, rel_angles=None):
        """One control cycle. Returns (u, predicted_trajectory, target_waypoint, safety_stop).

        ranges / rel_angles (the raw LiDAR scan) are only used by the 'escape turn' rule below.
        """
        while (self.idx < len(self.waypoints) - 1 and
               math.hypot(state[0] - self.waypoints[self.idx][0],
                          state[1] - self.waypoints[self.idx][1]) < self.wp_tol):
            self.idx += 1
        target = np.array(self.waypoints[self.idx])
        ob = lidar_points if len(lidar_points) else NO_OBSTACLE
        u, predicted = dwa.dwa_control(state.copy(), self.cfg, target, ob)
        # Escape turn: upstream DWA's anti-stuck rule always turns CLOCKWISE when blocked, which
        # can turn the robot INTO an obstacle's lane. We keep its "rotate in place" idea but
        # choose the direction ourselves: turn toward the side with more free LiDAR space.
        if ranges is not None and abs(u[0]) < 0.01 and abs(u[1]) > 0.5:
            fwd = np.abs(rel_angles) < np.pi / 2
            left = ranges[fwd & (rel_angles > 0)].mean()
            right = ranges[fwd & (rel_angles < 0)].mean()
            u[1] = abs(u[1]) if left > right else -abs(u[1])
        # Safety stop: if even the best trajectory would hit a LiDAR point, command zero velocity.
        stopped = dwa.calc_obstacle_cost(predicted, ob, self.cfg) == float("inf")
        if stopped:
            u = [0.0, 0.0]
        return u, predicted, target, stopped
