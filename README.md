# Robotic Arm Trajectory Generation

A C++ motion-control assignment that generates smooth, time-parameterized joint trajectories for a multi-axis robotic arm — the same core algorithm real robot controllers use to move between two poses without jerky, instantaneous jumps.

![Trajectory plot](images/trajectory_plot.png)
*(Plot regenerated from the algorithm below for a 4-joint move to (-20°, 35°, 0°, 30°) — matches the joint targets used when testing Part 2.)*

## Overview

Given a robotic arm's current joint angles and a target set of joint angles, the code computes how many "via points" are needed and what each joint's angle should be at every 50 ms tick between start and target — so a controller can step through the array and move every joint in a coordinated, constant-velocity motion that all joints complete at the same time.

Two versions are included:
- **Part 1** (`traject_gen_part1.cpp`) — a 2-joint version
- **Part 2** (`traject_gen_part2.cpp`) — extended to 4 joints, with non-blocking timing (sleeps for half the move duration instead of blocking for the whole thing)

## Algorithm

1. Read each joint's current position (`sp_angle_get()`, stubbed to 10° per the lab spec)
2. Find the largest angular range across all joints — that joint sets the pace
3. Clamp velocity (`VELO_MAX = 10°/s`) so the overall move takes at least 0.5 s, even for tiny movements
4. Compute total move time `tf = largest_range / velocity`
5. Compute the number of via points `nb = tf / 0.05s` (one point every 50 ms)
6. For each joint, linearly interpolate from its start angle to its target angle across `nb` points (`way_gen()`), then pack all joints' waypoints into a single `traj_buff[nb][NUM_JOINTS]` array
7. Print the full via-point table (`traj_set()`) — in Part 2, optionally sleep for half the move duration if running in non-blocking mode

This guarantees every joint arrives at its target at exactly the same time, moving at a shared, capped angular velocity — the standard approach to coordinated multi-joint motion.

## Contents

- `src/traject_gen_part1.cpp`, `src/traject_gen.h`, `src/main_part1.cpp` — Part 1: 2-joint trajectory generator
- `src/traject_gen_part2.cpp` — Part 2: 4-joint version with non-blocking sleep timing
- `images/trajectory_plot.png` — a Python recreation of the interpolation math, plotted for a real 4-joint test case
- `images/console-output-part1.png` — real console output from running the Part 1 generator
- `images/can-bus-monitor.png` — a CAN bus trace captured while working with the arm's control network

## Building

Both parts are plain C++ (no external dependencies beyond `<math.h>`, `<chrono>`, `<thread>` for Part 2) and build with any C++11-or-later compiler, e.g.:

```
g++ -std=c++11 src/traject_gen_part1.cpp src/main_part1.cpp -o traj_gen_part1
./traj_gen_part1
```
