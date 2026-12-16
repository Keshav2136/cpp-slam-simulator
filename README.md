# C++ SLAM Simulator

A small, dependency-free C++17 simulation of the core SLAM loop
(Simultaneous Localisation And Mapping): a robot drives through a walled
room, senses it with a simulated 360-degree range scanner, builds an
occupancy-grid map from a *drifting* odometry pose, corrects that pose
with correlative scan matching, and finally plans a route across the
map it built using A*.

Everything is simulated in-process. There is no ROS, no hardware, and no
external data: the "true world" is an ASCII grid in the source.

## What it demonstrates

- **Range sensing** by raycasting against the true world grid
  (`World::scan`, 36 beams over 360 degrees, 8 m max range).
- **Occupancy-grid mapping** with log-odds updates: beam endpoints add
  occupied evidence, cells along the beam add free evidence
  (`OccupancyGrid::update`).
- **Odometry drift**: the estimated pose accumulates a constant bias and
  heading drift, so the map would smear without correction.
- **Localisation by correlative scan matching**: every 4 steps the pose
  is corrected by searching small (dx, dy, dtheta) offsets for the pose
  whose scan endpoints best align with the endpoint point cloud already
  in the map (Gaussian likelihood field, coarse-to-fine search, with a
  motion prior so repetitive corridors cannot alias the pose away).
- **A\* path planning** on the estimated map: occupied cells are blocked,
  known-free cells cost 1, unobserved cells cost 2.5, so the planner
  prefers routes it has actually seen (`astar`).
- **Honest scoring**: final pose error vs ground truth and map accuracy
  over observed cells are printed at the end.

## Build and run

With CMake:

```sh
cmake -S . -B build
cmake --build build
./build/slam_sim
```

Or directly with g++:

```sh
g++ -std=c++17 -O2 -Wall -Wextra -Isrc src/Slam.cc src/main.cc -o slam_sim
./slam_sim
```

## Tests

```sh
cmake -S . -B build && cmake --build build && ctest --test-dir build
# or
g++ -std=c++17 -O2 -Wall -Wextra -Isrc src/Slam.cc tests/test_slam.cc -o test_slam
./test_slam
```

Tests cover raycast distance and max-range capping, occupied/free map
updates, single-scan map accuracy, scan matching recovering a drifted
pose, A* routing around obstacles without entering occupied cells, and
rejection of a ragged world grid.

## Example output

```
True world (# = wall):
########################
#......#...............#
...
Estimated map (# occupied, . free, ? unobserved, * A* path):
...
Steps driven: 119   scans: 120   scan-match corrections: 29
Final pose error (estimate vs truth): 0.03 m
Map accuracy on observed cells: 87.1%
A* path (2,2) -> (20,2) on estimated map: 25 cells, cost 24.0
```

## Layout

```
src/Slam.h / src/Slam.cc   world, scanner, occupancy grid, scan matching, A*
src/main.cc                demo drive, drift, correction, map + path printout
tests/test_slam.cc         self-contained checks, no test framework needed
```

## Limitations (read before believing the map)

- This is a teaching simulation, not a SLAM system. Real SLAM (graph
  SLAM, FastSLAM, visual SLAM) also estimates a trajectory history,
  handles loop closure, data association and sensor noise models; none
  of that is here.
- The scanner is noise-free and the world is a static grid of 1 m cells;
  raycasting steps in 2 cm increments, so ranges are approximate.
- Scan matching is a brute-force local search: it only works when the
  drift is already small (within about 1.5 m / 0.2 rad) and the map has
  distinctive structure nearby. It can lock onto the wrong alignment in
  symmetric rooms.
- The robot follows fixed waypoints with perfect ground-truth motion;
  only the *estimated* pose drifts. There is no motion model sampling,
  no particles, and no covariance anywhere.
- A* treats unobserved cells as traversable at extra cost, so a planned
  path is not guaranteed collision-free in the true world.
