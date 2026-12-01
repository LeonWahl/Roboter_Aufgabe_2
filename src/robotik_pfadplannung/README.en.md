[Deutsch](README.md) | [English](README.en.md)

# Robotics Path Planning

Backend for topological path planning of an autonomous robot:

- manages the room topology (graph),
- reacts dynamically to closed or blocked doors,
- computes the mathematically shortest path using the A* algorithm.

Currently, it uses a fixed map hardcoded in `src/graph_provider.cpp` and `src/path_planner.cpp`.

**What is already implemented?**

- Graph data structures (`graph_structure.hpp`) and A* search (`a_star_solver.hpp` / `a_star_solver.cpp`).
- Topology management, door state service (`SetDoorState`), and distribution of blocked doors over `blocked_doors` (`graph_provider.cpp` and `path_planner.cpp`).
- Path following using `map -> base_link` TF and velocity output on `/cmd_vel` via a 20 Hz timer (`path_follower.cpp`).

**What is still open**

- Direct integration of the 2D occupancy grid map (`meine_karte2.yaml`) into the topological planning and paths in the repo.
- End-to-end tuning and refinement of door logic, start pose, and path following (`/cmd_vel`) across the full system.

## Directory Structure

- `include/robotik_pfadplannung/`: Header files (`.hpp`) for interfaces and libraries.
- `src/`: Implementation (`.cpp`) of nodes and algorithms (`a_star_solver`, `find_start_pose`, `graph_provider`, `path_follower`, `path_planner`).
- `config/`: Nav2 / costmap configuration (`nav2_params_partial.yaml`).
- `launch/`: Launch files (`system.launch.py`).
- `msg/` & `srv/`: Custom ROS 2 interfaces.

## What Does What?

### Core Nodes

- `src/graph_provider.cpp`
    - builds the topological layout of rooms and doors at startup,
    - provides the `/set_door_state` service to dynamically open or close doors, highlights affected edges in red in RViz, and broadcasts the updated state to the planner.

- `src/path_planner.cpp`
    - continuously listens for door state updates,
    - computes the optimal path via A* when `/get_path` is called, and publishes the path as an orange line in RViz.

- `src/path_follower.cpp` - queries the robot pose via `tf2` and publishes `geometry_msgs/msg/Twist` on `/cmd_vel` on a 20 Hz timer.

- `src/find_start_pose.cpp` - handles driving to the start pose in the `map` frame.

- `launch/system.launch.py` - launches the package components together.

### Algorithms & Data Structures

- `include/robotik_pfadplannung/graph_structure.hpp` - defines basic C++ data structures for a `Node` (nodes with X/Y coordinates) and an `Edge` (connections between rooms).

- `include/robotik_pfadplannung/a_star_solver.hpp` - contains the mathematical logic of the A* search algorithm including Euclidean distance as heuristic.

### Custom Interfaces

- `msg/GraphState.msg` - transmits the list of currently blocked rooms/doors between nodes.
- `srv/SetDoorState.srv` - service to change the state of a door.
- `srv/GetPath.srv` - main interface for path queries.

## Useful ROS 2 Commands for This Project

### 1. Build & Source Workspace

```bash
colcon build --packages-select robotik_pfadplannung
source install/setup.bash
```

### 2.1. Start System via Launch File

```bash
ros2 launch robotik_pfadplannung system.launch.py
```

### 2.2. Or Start Individual Nodes

```bash
ros2 run robotik_pfadplannung graph_provider
ros2 run robotik_pfadplannung path_planner
ros2 run robotik_pfadplannung path_follower
ros2 run robotik_pfadplannung find_start_pose
```

### 3. Call & Test Services

#### Request a Path (Normal or Rerouted):

```bash
ros2 service call /get_path robotik_pfadplannung/srv/GetPath "{start_node_name: 'Raum_1', target_node_name: 'Raum_2'}"
```

#### Close a Door (Force Detour):

```bash
ros2 service call /set_door_state robotik_pfadplannung/srv/SetDoorState "{door_node_name: 'Flurtür_1', is_open: false}"
```

#### Reopen a Door:

```bash
ros2 service call /set_door_state robotik_pfadplannung/srv/SetDoorState "{door_node_name: 'Flurtür_1', is_open: true}"
```

### 4. System Diagnostics

```bash
ros2 topic list
ros2 topic echo /blocked_doors
ros2 node info /path_planner_node
ros2 run rviz2 rviz2
```