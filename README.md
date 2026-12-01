# Warehouse AMR: LiDAR navigation and dynamic obstacle avoidance

This is a small simulation of a delivery robot driving around a warehouse. It scans its surroundings with a simulated LiDAR, plans a route with A*, steers with the Dynamic Window Approach (DWA), and has to avoid a person who walks into its aisle while it's working.

I built it to learn how the pieces of a mobile robot fit together, since I hadn't done robotics before. It's all in Python, with no ROS and no real hardware.

One thing to be clear about up front: the DWA controller is not mine. It comes from [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) by Atsushi Sakai (MIT licence), and I include that one file unchanged in `third_party/`. Everything else here is my own work: the warehouse, the LiDAR, the robot model, the A* planner, the code that feeds LiDAR readings into DWA, the metrics and the experiments. See [NOTICE.md](NOTICE.md).

![start](screenshots/demo_1_start.png)

There's a 63 second demo video at [`results/demo.mp4`](results/demo.mp4). The robot does three delivery legs, and a person shows up during the first one.

| Person spotted by the LiDAR | Closest point (robot swerving) | End of the mission |
|---|---|---|
| ![](screenshots/demo_2_person_detected.png) | ![](screenshots/demo_3_closest_approach.png) | ![](screenshots/demo_4_final.png) |

## The idea

A warehouse robot needs to know where it's going, notice things that aren't on its map (people, forklifts, a dropped box), and not hit them. This project runs that loop from start to finish:

```
 warehouse (the "real" world, hidden from the robot)
        |
        v  rays are cast against it
   simulated LiDAR --> obstacle points --> DWA (from PythonRobotics) --> speed + turn rate
        ^                                        ^                            |
        |                                        | next waypoint              v
        +----------- robot pose <---- motion model             A* route on the shelf map
```

The robot never looks at the warehouse directly. It only sees the points the LiDAR returns, and those points are what DWA treats as obstacles. The original PythonRobotics example uses a fixed list of obstacles instead.

To check the LiDAR is really what makes the avoidance work, I added a `--blind` mode where the person is invisible to the sensor. Same code, same scenario, and the robot drives into them.

## What each file does

| File | What it does |
|---|---|
| `warehouse.py` | The 20 m x 10 m world: walls, two rows of shelves, and one walking person (0.3 m radius, 0.3 m/s) who appears at a chosen time. It also has the ground-truth collision check, which I only use for measuring. The robot never reads it. |
| `lidar.py` | 180 rays around the robot, 6 m range, a little Gaussian noise. Rays are tested against the shelves (rectangles) and the person (a circle), and the hits are turned into x, y points in world coordinates. |
| `robot.py` | A differential-drive robot with state `[x, y, yaw, v, omega]`. Its real body radius is 0.30 m. |
| `navigation.py` | A* on the known shelf map, waypoint following, and the call into DWA with the live LiDAR points. It also holds my safety stop and escape-turn rule. |
| `metrics.py` | Counts what actually happened: legs completed, time, path length, collisions, safety stops, DWA cycles, compute time and the closest gap to the person. |
| `render.py` | Draws everything with Matplotlib: shelves, robot, rays, hit points, route, DWA's chosen path, person and goal. |
| `main.py` | The simulation loop and command-line options. |
| `experiments.py` | Runs the batch of scenarios and writes the results files. |

## How the algorithms work

**LiDAR.** Each ray is a point plus a direction. For a shelf, I find where the ray enters the box. For the person, I solve a quadratic to find where it hits the circle. The nearest hit along the ray is the range. Rays that hit nothing report the maximum range and don't become obstacle points.

**A*.** The map is a grid of 25 cm cells. Walls and shelves are inflated by 0.6 m so the route stays clear of them. The route is thinned out to one waypoint every 2.5 m. The planner doesn't know the person exists. Dealing with them is DWA's job.

**DWA.** Every 0.1 seconds it does this:
1. Work out which speed and turn-rate pairs the robot can reach right now, given its acceleration limits.
2. Simulate each pair forward for 4 seconds.
3. Give each simulated path a cost: `0.15 * heading error + 1.0 * (max speed - speed) + 1.0 / distance to nearest obstacle`. If a path gets within 0.45 m of any LiDAR point (0.30 m body plus 0.15 m margin), it's thrown out.
4. Do the first step of the cheapest path, then scan again and repeat.

## What I changed around DWA, and why

1. I feed it live LiDAR points instead of a fixed obstacle list.
2. I added a safety stop. If even the best path would touch a LiDAR point, the robot's speed is set to zero.
3. I replaced the escape turn. When DWA is blocked, upstream always turns the robot clockwise. In one test that turned it straight into the person's lane. I kept the idea of rotating in place, but now it turns toward whichever side has more free LiDAR space. This is in `Navigator.command` in `navigation.py`.
4. I tuned a few settings. One example: with waypoints only 1 m apart, the robot kept circling a waypoint it couldn't turn tightly enough to reach. Spacing them 2.5 m apart fixed that.

## Results

Everything below is measured by this code. The mission has three legs, about 36 m in total: dock (2, 2) to pick (18, 2) to (18, 6.2) to drop (2, 6.2). The person appears in the bottom aisle and walks west. They don't react to the robot. A collision means the robot's true body overlapped a wall, shelf or the person, counted once per contact.

### The demo run

This is `python main.py`, with the person in lane y = 2.0, appearing at t = 10 s.

| legs done | time | path | collisions | safety stops | DWA cycles | closest gap to person | mean DWA time |
|---|---|---|---|---|---|---|---|
| 3 of 3 | 101.4 s | 37.0 m | 0 | 0 | 1014 | 0.59 m | 19 ms |

With the person hidden from the LiDAR (`python main.py --blind`), the same run has 1 collision (the robot overlaps the person by 0.43 m).

### The experiment (`python experiments.py`)

| mode | episodes | fully successful | legs completed | collisions | mean time [s] | mean path [m] | mean DWA [ms] |
|---|---|---|---|---|---|---|---|
| no person (baseline) | 1 | 1/1 | 3/3 | 0 | 94.1 | 36.1 | 22.3 |
| LiDAR + DWA, scenarios I tuned on | 9 | 7/9 | 27/27 | 2 | 103.8 | 36.6 | 20.5 |
| LiDAR blind (control), same scenarios | 9 | 3/9 | 27/27 | 6 | 94.1 | 36.1 | 20.7 |
| LiDAR + DWA, held-out lanes | 4 | 3/4 | 9/12 | 0 | 93.4 | 37.0 | 19.3 |
| LiDAR blind (control), held-out lanes | 4 | 2/4 | 12/12 | 2 | 93.6 | 36.1 | 20.2 |

"Fully successful" means every leg finished with zero collisions. Every episode is in `results/experiment_results.json`.

Some things to keep in mind when reading this:
- The "tuned" scenarios are 3 person lanes (y = 1.5, 2.0, 2.5) times 3 appearance times. I adjusted the DWA weights while looking at these, so the numbers flatter the robot. The three appearance times behave almost identically, so it's really 3 different situations, not 9.
- The "held-out" lanes (y = 1.0, 1.35, 2.15, 2.4) were not used for tuning. That's only 4 episodes, so it's not a statistical result.
- A blind run that "succeeds" is one where the person just happens to walk past without touching the robot's path.
- It's one moving obstacle in one map. It shows the idea works, and it says nothing about real-world safety.

### Where it fails

| case | what happens |
|---|---|
| Person in lane y = 2.5, appearing at 10 s or 12 s (2 of the 9 tuned runs) | The robot freezes (46 safety stops) and the person walks into it, giving 1 collision. See `screenshots/failure_case_3_closest_approach.png`. |
| Held-out lane y = 2.4 | The robot didn't finish leg 1 within the 70 s limit. There were no collisions and no safety stops. I haven't worked out why. |
| The root cause | DWA treats every LiDAR point as standing still. It has no idea the person is moving, so it only reacts once safe paths have already run out. |

## What I didn't do

- I didn't use the `lidar_to_grid_map` module from PythonRobotics. The A* grid is built once from the known shelf layout. The robot doesn't build a map from its scans, and it doesn't localize. It's given its true position.
- There's no D* Lite and no global replanning when the robot is blocked. In this project "replanning" means DWA's re-plan every 0.1 s (counted as `dwa_replans`), plus the safety stops.
- No ROS 2, no Gazebo, no real robot, no multiple robots, no SLAM, and no study of how sensor noise affects things.

## Running it

On Windows (PowerShell):

```powershell
git clone https://github.com/shreya-singal/warehouse-amr-lidar-dwa.git
cd warehouse-amr-lidar-dwa
python -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt

python main.py --live            # live Matplotlib window
python main.py                   # saves screenshots and results/demo_demo.mp4 (needs ffmpeg, otherwise a GIF)
python main.py --blind --no-video --tag blind_control   # control run: the LiDAR can't see the person
python main.py --person-y 2.5 --no-video --tag failure_case
python main.py --no-person --no-video --tag baseline
python experiments.py            # takes about 8 minutes on 2 cores
```

Options: `--person-y`, `--spawn`, `--no-person`, `--blind`, `--live`, `--no-video`, `--tag`. I used Python 3.12 with NumPy and Matplotlib. The code is at the top level, the upstream DWA file is in `third_party/`, and outputs go to `results/` and `screenshots/`.

## What I'd do next

The biggest gap is that the robot can't tell the person is moving. I'd estimate their velocity from consecutive scans and predict where they'll be inside DWA's simulated paths. After that, I'd add LiDAR occupancy mapping with the PythonRobotics module, add D* Lite for replanning, and move the whole thing to ROS 2 and Nav2 with a Gazebo warehouse.

## Credits

The DWA controller is by Atsushi Sakai and Göktuğ Karakaşlı, from PythonRobotics (MIT). Everything else is by Rahul Singal.
