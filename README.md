# simple_go2_slam

2D mapping and autonomous navigation for the **Unitree Go2 EDU**, using only its
built-in L1 lidar and odometry. It builds a map with SLAM Toolbox, localizes in it
with AMCL and walks to a goal with Nav2 (ROS 2 Humble). It also includes a benchmark
that compares three Nav2 local controllers on the real robot: **DWB**,
**Regulated Pure Pursuit (RPP)** and **MPPI**.

![Planned and walked paths of the DWB, RPP and MPPI runs on the lab map](docs/images/navigation_paths.png)

*Nine successful autonomous runs on the lab map, three per controller. Positions are the robot's own AMCL estimate.*

## How it works

```mermaid
flowchart LR
  subgraph robot["Go2 EDU"]
    lidar["L1 lidar cloud"]
    odom["Unitree odometry"]
    bridge["go2_cmd_vel_bridge<br/>(Jetson)"] --> sport["Sport API"]
  end
  subgraph pc["PC (ROS 2 Humble container)"]
    relay["Relays<br/>clock offset, base_link frame"] --> scan["2D scan<br/>front 180°"]
    scan --> slam["SLAM Toolbox<br/>(mapping)"]
    slam --> map["Saved map"]
    map --> nav["AMCL + Nav2<br/>DWB, RPP or MPPI"]
    scan --> nav
  end
  lidar --> relay
  odom --> relay
  nav -->|"/cmd_vel"| bridge
```

- **Clock offset.** The Go2 stamps lidar and odometry with an internal clock that is not
  synchronized with the PC. The offset is measured automatically at every start.
- **Laser scan.** The lidar cloud is moved into the robot frame, three clouds are merged,
  and the points between 0.20 and 0.45 m in height become a 2D scan.
- **Motion bridge.** The Go2 does not listen to `/cmd_vel`, so a small node on the Jetson
  translates it into Sport API requests. It limits the speed (0.20 m/s, 0.50 rad/s by
  default) and stops the robot if commands stop arriving for 0.5 s.

## Requirements

| | Robot (Jetson) | PC |
|---|---|---|
| ROS 2 | Foxy | Humble (we run it in a container) |
| Runs | `go2_cmd_vel_bridge` | Everything else, including RViz |
| Needs | `unitree_api`, Cyclone DDS | Nav2, SLAM Toolbox, Cyclone DDS |
| Address in our setup | 192.168.123.18 | 192.168.123.50 |

Connect both with an Ethernet cable on the subnet 192.168.123.0/24. Then set the same
variables in **every terminal on both computers**:

```bash
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

To check the connection, `ros2 topic hz /utlidar/robot_odom` on the PC should show messages arriving.

## Build

On the PC:

```bash
source /opt/ros/humble/setup.bash
mkdir -p /root/ros2_ws/src && cd /root/ros2_ws/src
git clone https://github.com/rmherval/simple_go2_slam.git
cd /root/ros2_ws
apt update && apt install -y ros-humble-rmw-cyclonedds-cpp
rosdep update && rosdep install --from-paths src/simple_go2_slam --ignore-src -y
colcon build --packages-select simple_go2_slam
source install/setup.bash
```

Every new PC terminal needs the two `source` lines. If your workspace is not
`/root/ros2_ws`, change the paths below.

On the robot, build the motion bridge as described in
[go2_cmd_vel_bridge/README.md](go2_cmd_vel_bridge/README.md). It is only needed for navigation.

## 1. Make a map

```bash
ros2 launch simple_go2_slam slam.launch.py
```

Drive the robot slowly with its remote control, and return to places it has already seen
so that the map can close loops. Before stopping the launch, save the map from a second terminal:

```bash
ros2 run nav2_map_server map_saver_cli -f /root/ros2_ws/src/simple_go2_slam/maps/my_map
```

## 2. Navigate

> **The robot will walk by itself.** Clear the area and keep the remote control in hand.

On the robot, start the motion bridge:

```bash
source /opt/ros/foxy/setup.bash
source /home/unitree/cyclonedds_ws/install/setup.bash
source /home/unitree/ros_ws/install/setup.bash
ros2 run go2_cmd_vel_bridge cmd_vel_bridge
```

On the PC:

```bash
ros2 launch simple_go2_slam navigation.launch.py \
  map:=/root/ros2_ws/src/simple_go2_slam/maps/lab_map_v3.yaml controller:=dwb
```

In RViz:

1. Set the robot's real position with **2D Pose Estimate**, and check that the scan lies on the walls.
2. Send a destination with **2D Goal Pose**.

To cancel a goal:

```bash
ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal "{}"
```

| Launch argument | Default | Meaning |
|---|---|---|
| `map` | required | Absolute path of the map YAML file |
| `controller` | `dwb` | `dwb`, `rpp` or `mppi` |
| `max_vel` | `0.20` | Top forward speed in m/s. The bridge has its own 0.20 m/s limit, so raise both |
| `params_file` | `config/nav2_params.yaml` | Nav2 parameters |
| `use_ekf` | `false` | Fuse odometry and IMU instead of using the Unitree odometry directly |
| `clock_offset` | `auto` | Clock offset in seconds, or `auto` to measure it |

`slam.launch.py` also accepts `use_ekf` and `clock_offset`.

## Controller comparison

Same route (about 6 m, through a doorway), speed limit (0.20 m/s) and goal tolerance
(10 cm, 0.25 rad) for all three. Values are mean ± standard deviation.

| Controller | Time (s) | Walked (m) | Final position error (cm) | Final heading error (°) | Recoveries per run |
|---|---|---|---|---|---|
| DWB | 34.1 ± 0.6 | 6.01 ± 0.15 | 5.6 ± 1.9 | 11.7 ± 2.1 | 0.3 ± 0.6 |
| RPP | 39.6 ± 2.1 | 6.17 ± 0.20 | 6.8 ± 2.4 | 12.5 ± 0.8 | 1.0 ± 1.0 |
| MPPI | 34.6 ± 4.0 | 6.12 ± 0.27 | 9.3 ± 0.3 | 2.3 ± 2.5 | 0.0 ± 0.0 |

In these runs MPPI arrived best aligned with the goal heading, DWB had the most regular
times, and RPP was the slowest on average.

These are three **selected successful runs** per controller, so they show how each one
performs when it reaches the goal, not how often it succeeds. Errors are measured with the
robot's own localization, not with an external reference.

Raw data and plots are in [results/](results/README.md). To repeat the benchmark, follow
[BENCHMARK.md](BENCHMARK.md).

## Repository layout

| Path | Contents |
|---|---|
| `launch/` | Mapping and navigation launch files |
| `config/` | Nav2, controller, laser scan and EKF parameters |
| `simple_go2_slam/` | Python nodes: relays, clock offset, RViz markers, metrics logger |
| `go2_cmd_vel_bridge/` | C++ motion bridge that runs on the robot |
| `maps/` | Saved lab maps (`lab_map_v3` is the one used in the comparison) |
| `scripts/` | Plotting script for the benchmark, camera helper |
| `results/` | Data and figures of the controller comparison |

## Known limitations

- Glass is hard to see for the lidar, so walls and cupboards made of glass may be missing from the map.
- Only the front 180° are used, so the robot does not see obstacles behind it.
- The comparison covers one route without added or moving obstacles.

## Authors

Rosa María Hernández Valero and Rubén Santana Lorenzo, University of Southern Denmark (SDU).
Made for the course *Adaptive Embodied Control System*, Master of Drones and Autonomous Systems.
