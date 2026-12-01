[Deutsch](README.md) | [English](README.en.md)

# Topic 2 – Rail-Like Routing: Topological Planning
### Autonomous Navigation on Topological Graphs with Maximum Obstacle Clearance

**[Vladyslav, Boris, Leon]**  
*Robotics, Summer Semester 2026*

## Problem Specification

- **Task:** Development of an autonomous navigation system for an entire building floor. A topological graph of named reference points is laid over a detailed occupancy grid map. The robot must find the shortest path while maintaining safe clearances from obstacles.
- **Environment Abstraction:** Transformation of a high-resolution occupancy grid map (multi-room floor) into a logical, named topological graph.
- **Path Optimization:** Computation of the mathematically shortest path between two named nodes (A to B) via graph search.
- **Safety Clearance:** Optimization of distance to all walls and obstacles during motion to prevent collisions.

## Task Breakdown

- **Vladyslav:** Graph, path planning, A* algorithm & refinement.
- **Boris:** Online line finder, Voronoi planner & commenting.
- **Leon:** Mapping, path planning, online line finder, Voronoi planner & translations/refinements.

## Workspace Structure

The ROS 2 workspace (developed and tested on ROS 2 Jazzy) bundles the Volksbot base stack together with sensors and drivers:

```text
src/
├── epos2_motor_controller/     # Motor control
├── online_line_finder/         # Adapted variant for door state detection
├── robotik_pfadplannung/       # Topological graph, A*, path planner
│   ├── include/robotik_pfadplannung/
│   ├── src/                    # a_star_solver, find_start_pose, graph_provider, path_follower, path_planner
│   ├── config/
│   ├── launch/
│   ├── msg/
│   └── srv/
├── sick_tim/                   # SICK LiDAR driver
├── sllidar_ros2/               # Slamtec RPLIDAR driver
├── volksbot_bringup/           # Bringup, Nav2, SLAM Toolbox, RViz & maps (maps/meine_karte2.*)
├── volksbot_driver/            # Robot model (URDF/meshes), IMU/joy configs & base launch files
└── voronoi_planner_v/          # Maximum obstacle clearance / Voronoi paths

```

Package-specific notes are located in the respective `README.md` files under `src/`.

## Configuration & Maps

* **Bringup & Navigation Configs:** `src/volksbot_bringup/config/` (`nav2_params.yaml`, `ekf.yaml`, `slam_toolbox/`, `bt/`).
* **Occupancy Grid Map:** `src/volksbot_bringup/maps/meine_karte2.yaml` (with `meine_karte2.pgm`), recorded using SLAM and Nav2 with the SICK LiDAR.
