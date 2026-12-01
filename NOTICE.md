# Attribution

This project uses one file from [AtsushiSakai/PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics)
(MIT License, Copyright (c) 2016 - now Atsushi Sakai and other contributors). That file is included unmodified in
`third_party/`, with the original licence text in `third_party/LICENSE-PythonRobotics`.

**Upstream code (NOT written by me, used unmodified):**
`PathPlanning/DynamicWindowApproach/dynamic_window_approach.py` - Dynamic Window Approach by Atsushi Sakai and Goktug Karakasli.
It is imported by `navigation.py` and has not been edited.

**My own code (everything outside `third_party/`):** warehouse world, ray-casting LiDAR, differential-drive robot,
A* global planner, the LiDAR -> DWA integration (including the escape-turn rule), metrics, rendering and experiments.
