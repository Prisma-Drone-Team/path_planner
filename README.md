# Path Planner Package

This ROS 2 package provides 3D path planning capabilities using OMPL (Open Motion Planning Library) and FCL (Flexible Collision Library) for obstacle avoidance based on octomaps.

## Features

- **3D Path Planning**: Three-dimensional path planning in complex environments
- **Obstacle Avoidance**: Uses octomap and FCL for collision detection and avoidance
- **Path Optimization**: Automatic path optimization to reduce waypoint count
- **OMPL Algorithms**: Support for RRT*, Informed RRT* and other state-of-the-art planners
- **ROS 2 Integration**: Publishes paths in `nav_msgs::msg::Path` format compatible with `traj_interp`

## Architecture

The package consists of:

1. **Path Planner Library** (`planner.h/cpp`): Core path planning with OMPL/FCL
2. **Path Planner Node** (`path_planner_node.h/cpp`): ROS 2 interface for path planning
3. **Move Manager Node** (`move_manager_node.h/cpp`): Command orchestrator that decides routing
4. **Configuration**: Parameters for workspace bounds, robot geometry and planning settings
5. **Launch Files**: Scripts to start the nodes with proper configuration

### Command Flow Architecture

```
String Commands → Move Manager → Path Planner (for flyto) → Traj Interp → PX4
                              → Traj Interp (for go/takeoff/land)
```

- **flyto(frame)**: Uses path planning with obstacle avoidance
- **go(x,y,z)**: Direct path without obstacle avoidance  
- **takeoff()**: Direct vertical motion to takeoff altitude
- **land()**: Direct vertical motion to ground level
- **stop()**: Immediate trajectory termination

## Topics

### Move Manager Node

#### Subscribed Topics
- `/move_manager/command` (`std_msgs::msg::String`): High-level string commands
- `/path_planner/status` (`std_msgs::msg::String`): Path planner status monitoring
- `/trajectory_interpolator/status` (`std_msgs::msg::String`): Trajectory executor status
- `/px4/odometry/out` (`nav_msgs::msg::Odometry`): Current drone position

#### Published Topics  
- `/move_base_simple/goal` (`geometry_msgs::msg::PoseStamped`): Goals for path planner
- `/trajectory_path` (`nav_msgs::msg::Path`): Direct paths to trajectory interpolator
- `/move_manager/status` (`std_msgs::msg::String`): Overall system status

### Path Planner Node

#### Subscribed Topics
- `/move_base_simple/goal` (`geometry_msgs::msg::PoseStamped`): Target goal to reach
- `/px4/odometry/out` (`nav_msgs::msg::Odometry`): Current drone position and orientation  
- `/octomap_binary` (`octomap_msgs::msg::Octomap`): Obstacle map for collision checking
- `/initialpose` (`geometry_msgs::msg::PoseWithCovarianceStamped`): Initial pose (optional)

#### Published Topics
- `/trajectory_path` (`nav_msgs::msg::Path`): Planned path for `traj_interp` execution
- `/path_planner/status` (`std_msgs::msg::String`): Current planner status

## Parameters

### Topic Configuration
- `path_topic`: Topic to publish the planned path (default: "/trajectory_path")
- `goal_topic`: Topic to receive goal poses (default: "/move_base_simple/goal")
- `odometry_topic`: Odometry topic (default: "/px4/odometry/out")
- `octomap_topic`: Octomap topic (default: "/octomap_binary")

### Planning Parameters
- `planning_timeout`: Maximum time for planning (default: 5.0 seconds)
- `robot_radius`: Robot radius for collision checking (default: 0.3 meters)
- `verbose_planning`: Enable verbose OMPL output (default: false)

### Workspace Bounds
- `workspace_x_min/max`: X-axis workspace limits (default: -20.0/20.0)
- `workspace_y_min/max`: Y-axis workspace limits (default: -20.0/20.0)
- `workspace_z_min/max`: Z-axis workspace limits (default: 0.0/10.0)

### Move Manager Parameters
- `takeoff_altitude`: Default takeoff altitude (default: 1.5 meters)
- `simulation`: Enable simulation mode with TF publishing (default: false)
- `command_topic`: Topic to receive string commands (default: "/move_manager/command")
- `status_topic`: Topic to publish overall status (default: "/move_manager/status")

## Usage

### 1. Package Build

```bash
cd /home/simone/docker_dev/sitl_utils/ros2_ws-src
colcon build --packages-select path_planner
source install/setup.bash
```

### 2. Node Launch

```bash
# Full system (both path planner and move manager)
ros2 launch path_planner full_system.launch.py

# Full system in simulation mode with TF publishing
ros2 launch path_planner full_system.launch.py simulation:=true

# Individual nodes
ros2 launch path_planner path_planner.launch.py
ros2 launch path_planner move_manager.launch.py simulation:=true
```

### 3. Sending Commands

```bash
# Fly to a specific frame with obstacle avoidance
ros2 topic pub /move_manager/command std_msgs/msg/String "data: 'flyto(target_frame)'"

# Direct movement to coordinates
ros2 topic pub /move_manager/command std_msgs/msg/String "data: 'go(1.0,2.0,3.0)'"

# Takeoff to default altitude
ros2 topic pub /move_manager/command std_msgs/msg/String "data: 'takeoff()'"

# Land at current position
ros2 topic pub /move_manager/command std_msgs/msg/String "data: 'land()'"

# Stop current trajectory
ros2 topic pub /move_manager/command std_msgs/msg/String "data: 'stop()'"
```

### 4. Usage with RVIZ

1. Start RVIZ: `rviz2`
2. Add displays for:
   - `/trajectory_path` (Path)
   - `/octomap_binary` (OctoMap)
   - `/px4/odometry/out` (Odometry)
3. Use "2D Nav Goal" tool for direct path planner goals (bypassing move manager)

### 5. Integration with traj_interp

The system integrates seamlessly with `traj_interp`:

1. **Move Manager**: Receives string commands → decides routing strategy
2. **Path Planner**: Plans collision-free paths for complex navigation  
3. **Traj Interp**: Executes all paths with smooth interpolation → sends to PX4

## Supported Algorithms

- **RRT*** (default): Rapidly-exploring Random Tree Star
- **Informed RRT***: Optimized version of RRT* with informed sampling
- **RRTXstatic**: Dynamic variant of RRT* for changing environments

## Optimization Objectives

- **Path Length**: Minimizes total path length
- **Clearance**: Maximizes distance from obstacles  
- **Balanced**: Weighted combination of length and clearance

## Planner States

- `IDLE`: Waiting for goal
- `WAITING_ODOMETRY`: Waiting for odometry data
- `PLANNING`: Planning in progress
- `PATH_PUBLISHED`: Path successfully published
- `PLANNING_FAILED_*`: Various failure modes

## Dependencies

- ROS 2 Humble
- OMPL (Open Motion Planning Library)
- FCL (Flexible Collision Library)
- OctoMap
- Eigen3
- Boost

## Integration Notes

- Compatible with `traj_interp` for path execution
- Excludes teleop functionality (present in `trajectory_planner`)
- Uses only core path planning methods from `trajectory_planner`
- Optimized for PX4 drones with ENU coordinates
- Modular design allows easy algorithm swapping
