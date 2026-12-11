# Autonomous Navigation with ROS 1 Noetic

This project uses **ROS 1 Noetic** to guide a differential-drive robot through a **Gazebo** simulation. Given a goal pose in **RViz**, the robot estimates its position and heading with two extended Kalman filters (EKFs), plans a route with Navfn, and avoids obstacles using the Dynamic Window Approach (DWA).

The [`move_base_nav`](move_base_nav) package configures the ROS Navigation Stack’s `move_base` node, planners, costmaps, and map server. The [companion repository](https://github.com/p-ioakeimidis/robot-ekf-localization) contains the URDF robot model, Gazebo world, and EKF configurations.

<p align="center">
  <img src="https://github.com/user-attachments/assets/dfac23d2-5d9f-4aca-9be6-cdf984ac16d1" width="800" alt="Navigation demo showing the differential-drive robot following a planned route in simulation">
</p>

[Quick start](#quick-start) · [Navigation architecture](#navigation-architecture) · [Configuration](#configuration) · [ROS topics](#ros-topics)

## Quick start

### 1. Install dependencies

These commands assume Ubuntu 20.04, ROS 1 Noetic Desktop-Full, and Bash.

```bash
sudo apt update
sudo apt install git \
  ros-noetic-navigation \
  ros-noetic-robot-localization \
  ros-noetic-gazebo-ros-control \
  ros-noetic-diff-drive-controller \
  ros-noetic-hector-gazebo-plugins
```

### 2. Build the workspace

Build both repositories in the same catkin workspace. Skip the clone step for any repository already in `~/catkin_ws/src`.

```bash
source /opt/ros/noetic/setup.bash
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src
git clone https://github.com/p-ioakeimidis/robot-ekf-localization.git
git clone https://github.com/p-ioakeimidis/robot-autonomous-navigation.git

cd ~/catkin_ws
catkin_make
```

### 3. Launch the simulation

Run each block in a **separate terminal** and leave it running. Wait for the robot to appear in Gazebo before starting the filters.

**Terminal 1 — Gazebo, robot controller, and RViz**

```bash
source ~/catkin_ws/devel/setup.bash
roslaunch first_robot sim.launch
```

**Terminal 2 — Local EKF**

```bash
source ~/catkin_ws/devel/setup.bash
roslaunch local_localization local_ekf.launch
```

**Terminal 3 — Global EKF and GPS conversion**

```bash
source ~/catkin_ws/devel/setup.bash
roslaunch global_localization global_ekf.launch
```

**Terminal 4 — Map server and navigation**

```bash
source ~/catkin_ws/devel/setup.bash
roslaunch move_base_nav move_base_nav.launch
```

**GPS input check**

The [simulated GPS](https://github.com/p-ioakeimidis/robot-ekf-localization/blob/main/src/first_robot/urdf/gps.urdf.xacro) publishes on `gps_data`, while [`navsat_transform_node`](https://github.com/p-ioakeimidis/robot-ekf-localization/blob/main/src/global_localization/launch/global_ekf.launch) listens on `/navsat/fix`. Check both topics in a new terminal.

```bash
source ~/catkin_ws/devel/setup.bash
rostopic info /gps_data
rostopic info /navsat/fix
```

If `/gps_data` has a publisher and `/navsat/fix` has none, keep this relay running to pass GPS fixes to the localization stack.

```bash
rosrun topic_tools relay /gps_data /navsat/fix
```

### 4. Send a goal in RViz

1. In **Global Options**, check that **Fixed Frame** is set to `odom`.
2. Select **2D Nav Goal**. Click and hold on a nearby point in free space.
3. Drag the arrow to set the final heading, then release to send the goal.

Once the robot reaches the first goal, try a goal beyond an obstacle. In RViz, compare the global route with the shorter local trajectory that DWA updates as the robot moves.

## Navigation architecture

The **local EKF** combines wheel odometry and inertial measurements to estimate motion in `odom` at 50 Hz. The **global EKF** also uses GPS positions from `navsat_transform_node` to correct drift in `map` at 30 Hz.

The resulting transform chain is `map → odom → base_footprint → base_link`. Both costmaps use `base_footprint` as the robot frame.

| Component | Global planning | Local planning |
|---|---|---|
| Planner | Navfn (Dijkstra’s algorithm) | Dynamic Window Approach (DWA) |
| Costmap | Fixed grid with static, obstacle, and inflation layers | Rolling 10 m × 10 m window with obstacle and inflation layers |
| Decision | Find a low-cost path to the goal | Score trajectories by path tracking, progress toward the goal, and obstacle clearance |
| Output | Global path | Linear and angular velocity commands |

The map server publishes the static grid in `map`. Both costmap YAML files set `global_frame` to `odom`. Laser scans on `/scan` mark obstacles and clear free space in both costmaps.

<p align="center">
  <img src="https://github.com/user-attachments/assets/52d312a4-b562-4db7-ae9c-b54c780dd377" width="780" alt="ROS move_base architecture showing how the planners, costmaps, and robot controller interact">
  <br>
  <em>ROS Navigation Stack architecture from the <a href="http://wiki.ros.org/move_base">move_base documentation</a>.</em>
</p>

## Configuration

The [navigation launch file](move_base_nav/launch/move_base_nav.launch) loads the map, planner plugins, and costmap parameters.

| File | Default settings |
|---|---|
| [Static map](move_base_nav/config/maps/empty_map.yaml) | `empty_map.pgm` at 0.10 m per cell |
| [Shared costmap settings](move_base_nav/config/costmaps/costmap_common_params.yaml) | 2.5 m obstacle range, 3.0 m raytracing range, 0.15 m inflation radius |
| [Global costmap](move_base_nav/config/costmaps/global_costmap_params.yaml) · [Local costmap](move_base_nav/config/costmaps/local_costmap_params.yaml) | Fixed global grid and rolling local window |
| [Navfn](move_base_nav/config/planners/navfn_params.yaml) | Excludes unknown cells from the route |
| [DWA](move_base_nav/config/planners/dwa_params.yaml) | 3 s prediction horizon, 1.0 m/s maximum forward speed, 0.20 m position tolerance, 0.20 rad heading tolerance |

## ROS topics

| Topic | Purpose |
|---|---|
| `/tu_delft_base_control/odom` | Wheel odometry from the drive controller |
| `/imu` | Inertial measurements |
| `/odometry/gps` | GPS fixes converted to Cartesian coordinates |
| `/odometry/filtered_local` | Local EKF estimate in `odom` |
| `/odometry/filtered_global` | Global EKF estimate in `map` |
| `/map` | Static occupancy grid |
| `/scan` | Laser scans for obstacle detection |
| `/move_base_simple/goal` | Goal pose from RViz |
| `/move_base/goal` | Goal sent through the `move_base` action interface |
| `/move_base/NavfnROS/plan` | Full global path from Navfn |
| `/move_base/DWAPlannerROS/global_plan` | Portion of the global path used by DWA |
| `/move_base/DWAPlannerROS/local_plan` | Local trajectory selected by DWA |
| `/tu_delft_base_control/cmd_vel` | Velocity commands sent to the drive controller |

## Future work

- Compare DWA with the Timed Elastic Band (TEB) planner for trajectory smoothness.
- Extend obstacle avoidance to account for moving obstacles.
- Add online mapping with SLAM and support for multiple waypoints.
- Port the simulation and navigation configuration to ROS 2 and Nav2.

## Author

[Panagiotis Ioakeimidis](https://github.com/p-ioakeimidis) · Robotics, state estimation, and autonomous navigation
