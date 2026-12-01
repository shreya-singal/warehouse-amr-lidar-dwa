"""Warehouse AMR: LiDAR + A* + DWA simulation.   python main.py [--live] [--no-person] [--blind]"""
import argparse
import json
import os

import numpy as np

from lidar import Lidar
from metrics import Metrics, Timer
from navigation import Navigator
from robot import Robot
from warehouse import Warehouse

HERE = os.path.dirname(os.path.abspath(__file__))
START = (2.0, 2.0)
# Delivery legs: dock -> pick (bottom aisle) -> up the right end -> drop (middle aisle)
LEGS = [(18.0, 2.0), (18.0, 6.2), (2.0, 6.2)]
DT = 0.1
MAX_LEG_TIME = 70.0   # a leg that takes longer than this counts as failed


def simulate(legs=LEGS, with_person=True, sense_person=True, spawn_time=10.0,
             person_y=2.0, seed=0, record=False):
    """Closed loop: scan -> obstacle points -> DWA -> move. Returns (metrics, frames, wh)."""
    wh = Warehouse(spawn_time, person_y, with_person)
    lidar = Lidar(rng=np.random.default_rng(seed))
    robot, nav = Robot(*START), Navigator(wh)
    m, frames, t = Metrics(legs_total=len(legs)), [], 0.0

    for goal in legs:
        nav.set_goal(robot.xy, goal)
        t_leg = 0.0
        while not nav.reached(robot.xy) and t_leg < MAX_LEG_TIME:
            with Timer() as ts:
                ranges = lidar.scan(robot.pose, wh, t, sense_person)       # 1-4. LiDAR
                points = lidar.hits_world(robot.pose, ranges)              # 5.   world coords
            with Timer() as td:
                u, pred, target, stopped = nav.command(robot.state, points, ranges, lidar.rel_angles)  # 6-7. DWA
            m.scan_ms.append(ts.ms), m.dwa_ms.append(td.ms)
            m.control_cycles += 1
            m.safety_stops += int(stopped)
            if record:
                frames.append(dict(t=t, pose=robot.pose, ranges=ranges.copy(),
                                   rays=lidar.rays_world(robot.pose, ranges),
                                   points=points, pred=pred[:, :2].copy(), target=target,
                                   goal=np.array(goal), people=wh.circles(t),
                                   path=np.array(nav.global_path), stopped=stopped,
                                   trail=None, leg=legs.index(goal)))
            robot.step(u, DT)                                              # 8. move
            t, t_leg = t + DT, t_leg + DT
            m.update_collision(wh.collides(*robot.xy, robot.RADIUS, t))
            m.min_person_clearance_m = min(m.min_person_clearance_m,
                                           wh.person_clearance(*robot.xy, robot.RADIUS, t))
            if record:
                frames[-1]["xy_after"] = robot.xy
        if nav.reached(robot.xy):
            m.legs_done += 1
        else:
            break
    m.nav_time_s, m.path_length_m = t, robot.path_length
    return m, frames, wh


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--live", action="store_true", help="show a live Matplotlib window")
    ap.add_argument("--no-person", action="store_true", help="no dynamic obstacle")
    ap.add_argument("--blind", action="store_true", help="LiDAR ignores the person (control)")
    ap.add_argument("--no-video", action="store_true", help="skip saving the video")
    ap.add_argument("--person-y", type=float, default=2.0, help="lane the person walks in")
    ap.add_argument("--spawn", type=float, default=10.0, help="time [s] the person appears")
    ap.add_argument("--tag", default="demo")
    a = ap.parse_args()

    m, frames, wh = simulate(with_person=not a.no_person, sense_person=not a.blind,
                              spawn_time=a.spawn, person_y=a.person_y, record=True)
    print(json.dumps(m.summary(), indent=2))
    os.makedirs(os.path.join(HERE, "results"), exist_ok=True)
    with open(os.path.join(HERE, "results", f"{a.tag}_metrics.json"), "w") as f:
        json.dump(m.summary(), f, indent=2)

    import render
    if a.live:
        render.play_live(wh, frames)
    else:
        render.save_all(wh, frames, a.tag, make_video=not a.no_video)


if __name__ == "__main__":
    main()
