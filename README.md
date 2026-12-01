# Warehouse AMR: LiDAR-Based Navigation and Dynamic Obstacle Avoidance

A 2D simulation of an autonomous mobile robot (AMR) that carries out delivery legs in a warehouse.
The robot **senses with a simulated 360° LiDAR**, plans a route with **A\***, drives with the
**Dynamic Window Approach (DWA)**, and avoids a **person who walks into its aisle mid-mission**.

> Uses the Dynamic Window Approach from [AtsushiSakai/PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) (MIT).
> That one file is **included unmodified** in `third_party/` with its licence; it is **upstream code, not mine**. Everything else in this repository (world, sensor, robot, planner, the
> LiDAR-to-DWA integration, metrics, experiments) is my own work. See [NOTICE.md](NOTICE.md).

![start](screenshots/demo_1_start.png)

**Demo video:** [`results/demo.mp4`](results/demo.mp4) (about 63 s, full 3-leg mission with the person appearing during leg 1).

| Person detected by LiDAR | Closest approach (swerving) | Mission finished |
|---|---|---|
| ![](screenshots/demo_2_person_detected.png) | ![](screenshots/demo_3_closest_approach.png) | ![](screenshots/demo_4_final.png) |

---

## 1. What problem this solves

Warehouse AMRs must (a) know where they are going, (b) notice things the map does not contain (people, forklifts,
dropped pallets) and (c) not hit them. This project implements that closed loop end to end:

```
 Warehouse (ground truth)         the robot never reads this directly
        |
        v  ray casting
   Simulated LiDAR  ---->  hit points in WORLD frame  ---->  DWA (upstream)  ---->  [v, omega]
        ^                                                          ^                    |
        |                                                          | next waypoint      v
        +------------------- robot pose <---------- unicycle motion model        A* route on static map
```

The key point (and the thing I tested rather than assumed): **DWA's obstacles come from the live LiDAR scan**,
not from a hard-coded list as in the upstream example. With the person hidden from the LiDAR (`--blind` control) the
same code drives straight into them (see Results).

## 2. How it works (module by module)

| File | Responsibility |
|---|---|
| `warehouse.py` | 20 m x 10 m world: outer walls, two shelf rows with a cross-aisle, and one dynamic obstacle (a person, radius 0.3 m, walking at 0.3 m/s, appearing at a set time). Also the **ground-truth collision check** used only for measuring, never by the robot. |
| `lidar.py` | 180 rays over 360°, 6 m range, 2 cm Gaussian noise. Ray vs. rectangle (slab method) and ray vs. circle (quadratic). Converts hits to world-frame (x, y) points. |
| `robot.py` | Differential-drive (unicycle) model, state `[x, y, yaw, v, omega]`, same layout as upstream DWA. True body radius 0.30 m. |
| `navigation.py` | A\* global planner on an inflated occupancy grid of the **known static map**; waypoint following; calls upstream `dwa_control()` with LiDAR points; safety stop; escape-turn rule. |
| `metrics.py` | Counts what is measured: legs completed, time, path length, collision events, safety stops, DWA cycles, compute time, minimum clearance to the person. |
| `render.py` | Matplotlib scene: shelves, robot, LiDAR rays, red hit points, A\* route, DWA's chosen trajectory, person, goal. |
| `main.py` | The simulation loop (steps 1-8 above) and the command-line entry point. |
| `experiments.py` | Runs the robustness experiment and writes `results/experiment_results.json` and `experiment_table.md`. |

### Algorithms

**LiDAR ray casting.** Each ray is `p(s) = origin + s*direction`. For a shelf (axis-aligned box) the slab method finds the
entry distance; for the person (circle) I solve `|p(s) - c|^2 = r^2` and keep the smaller positive root. The nearest hit
over all objects is the range. Rays that hit nothing return the maximum range and are *not* turned into obstacle points.

**A\* (global route).** 8-connected grid (25 cm cells) built from the static map. Walls and shelves are inflated by 0.6 m so the
route keeps away from them. The route is down-sampled into a waypoint every 2.5 m. The planner does **not** know about the
person; avoiding them is the local planner's job.

**Dynamic Window Approach (local planner, upstream).** Every 0.1 s:
1. From the current speed and the acceleration limits, compute the window of reachable `(v, omega)` pairs.
2. For each pair, simulate the robot forward for a prediction horizon (4 s here) using the unicycle model.
3. Score each trajectory: `cost = 0.15 * heading_error_to_waypoint + 1.0 * (v_max - v_end) + 1.0 * 1/min_distance_to_obstacle`.
   A trajectory that comes within the robot's planning radius (0.45 m = 0.30 body + 0.15 margin) of any LiDAR point has infinite cost.
4. Execute the first command of the cheapest trajectory, then repeat with a fresh scan.

### My changes to the integration (and why)

1. **Live obstacles.** The upstream example takes a fixed obstacle array; here it is the current LiDAR hit list (world frame).
2. **Safety stop.** If even the best trajectory would touch a LiDAR point, the commanded velocity is set to zero.
3. **Escape turn.** Upstream DWA has an anti-stuck rule that, when blocked, always turns *clockwise*. In testing this made the robot
   turn *into* the person's lane when the person was below it. I kept the "rotate in place when blocked" idea but pick the direction
   myself: toward the side with more free LiDAR range (in `navigation.py`, `Navigator.command`).
4. **Parameters.** Speed 0.8 m/s max, 4 s horizon, waypoints 2.5 m apart. A 1 m waypoint spacing made the robot circle a waypoint it could
   not reach inside its turning radius; larger spacing fixed it.

## 3. Results (all numbers are measured by this code)

Mission: dock (2, 2) -> pick (18, 2) -> (18, 6.2) -> drop (2, 6.2), three legs, about 36 m. A person appears at 15 m along the
bottom aisle and walks west at 0.3 m/s. The person does **not** react to the robot. Collision = overlap of the robot's true 0.30 m
body with a wall, shelf or the person, counted as one event per contact.

### Headline run (`python main.py`, person lane y = 2.0, appears at t = 10 s)

| goal completion | time | path | collisions | safety stops | DWA cycles | min clearance to person | mean DWA time |
|---|---|---|---|---|---|---|---|
| 3/3 legs | 101.4 s | 37.0 m | **0** | 0 | 1014 | 0.59 m | 19 ms |

Same scenario with the person invisible to the LiDAR (`python main.py --blind`): **1 collision** (clearance -0.43 m, i.e. overlap).
That is the control showing the LiDAR is what makes the avoidance work.

### Robustness experiment (`python experiments.py`)

| mode | episodes | fully successful | legs completed | collisions | mean time [s] | mean path [m] | mean DWA [ms] |
|---|---|---|---|---|---|---|---|
| no person (baseline) | 1 | 1/1 | 3/3 | 0 | 94.1 | 36.1 | 22.3 |
| **LiDAR + DWA**, tuned scenarios | 9 | 7/9 | 27/27 | 2 | 103.8 | 36.6 | 20.5 |
| LiDAR blind (control), tuned scenarios | 9 | 3/9 | 27/27 | 6 | 94.1 | 36.1 | 20.7 |
| **LiDAR + DWA**, held-out lanes | 4 | 3/4 | 9/12 | 0 | 93.4 | 37.0 | 19.3 |
| LiDAR blind (control), held-out lanes | 4 | 2/4 | 12/12 | 2 | 93.6 | 36.1 | 20.2 |

"Fully successful" = all legs done with zero collisions. Full per-episode data: `results/experiment_results.json`.

**How to read this honestly:**
- The "tuned" set is 3 person lanes (y = 1.5, 2.0, 2.5) x 3 appearance times. I tuned the DWA weights while looking at these lanes, so they
  are optimistic. The three appearance times give almost identical outcomes, so this is effectively 3 distinct situations, not 9.
- The "held-out" set is 4 other lanes (y = 1.0, 1.35, 2.15, 2.4) that I did **not** tune on. They are still just 4 episodes, not a statistical claim.
- Blind-control episodes that "succeed" are ones where the person simply walks past without touching the robot's path.
- This is **one** moving obstacle in **one** map. It shows the mechanism works; it is not a safety validation.

### Known failures (kept in, not hidden)

| case | what happens |
|---|---|
| Person lane y = 2.5, appears at 10 s or 12 s (2 of 9 tuned episodes) | Robot freezes (46 safety stops) while the oblivious person walks into it: 1 collision. See `screenshots/failure_case_3_closest_approach.png`. |
| Held-out lane y = 2.4 | Robot did not finish leg 1 within the 70 s limit (0 collisions, 0 safety stops). I did not investigate the cause. |
| Why these happen | DWA treats every LiDAR point as **static**. It has no velocity estimate for the person, so it only reacts once a collision-free trajectory is already scarce. |

## 4. Not implemented (so I do not claim it)

- `Mapping/lidar_to_grid_map` (occupancy-grid mapping from LiDAR) is **not** used. The A\* grid is built once from the known static map; the robot
  does not build a map from its scans and does not localize (it uses ground-truth pose).
- No D\* Lite or global replanning when blocked. "Replanning" here means the DWA local re-plan every 0.1 s (counted as `dwa_replans`) plus
  safety stops.
- No ROS 2 / Gazebo, no real hardware, no multi-robot coordination, no sensor-noise sweep or SLAM.

## 5. Run it

Windows (PowerShell):

```powershell
git clone https://github.com/shreya-singal/warehouse-amr-lidar-dwa.git
cd warehouse-amr-lidar-dwa
python -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt

python main.py --live            # live Matplotlib window
python main.py                   # saves screenshots + results/demo_demo.mp4 (needs ffmpeg, else GIF)
python main.py --blind --no-video --tag blind_control   # control: LiDAR cannot see the person
python main.py --person-y 2.5 --no-video --tag failure_case
python main.py --no-person --no-video --tag baseline
python experiments.py            # about 8 minutes on 2 cores
```

Options: `--person-y`, `--spawn`, `--no-person`, `--blind`, `--live`, `--no-video`, `--tag`.
Tested with Python 3.12, NumPy, Matplotlib. Layout: code at the top level, upstream DWA in `third_party/`, outputs in `results/` and `screenshots/`.

## 6. Where to go next

Estimate the person's velocity from consecutive scans and predict their position inside DWA's rollout; add LiDAR occupancy mapping with the
upstream module; add D\* Lite for global replanning; port the loop to ROS 2 / Nav2 with a Gazebo warehouse.

## 7. Credits

DWA: Atsushi Sakai and Goktug Karakasli, PythonRobotics (MIT). Everything else: Rahul Singal.
