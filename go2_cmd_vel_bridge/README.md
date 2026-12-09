# Go2 `cmd_vel` bridge

This package is built in the ROS 2 workspace on the robot, where
`unitree_api` is installed. It converts `geometry_msgs/msg/Twist` on `/cmd_vel`
to Unitree Sport API requests on `/api/sport/request`.

The bridge uses API `1008` (`Move`) and API `1003` (`StopMove`). It does not
publish to `/lowcmd` and does not send `BalanceStand` automatically.

## Build on the robot

Copy this `go2_cmd_vel_bridge` directory into `/home/unitree/ros_ws/src`, then:

```bash
cd /home/unitree/ros_ws
source /opt/ros/foxy/setup.bash
source /home/unitree/ros_ws/install/setup.bash
colcon build --packages-select go2_cmd_vel_bridge --symlink-install
source /home/unitree/ros_ws/install/setup.bash
```

## Run

```bash
ros2 run go2_cmd_vel_bridge cmd_vel_bridge
```

Defaults are deliberately conservative: `0.20 m/s` forward/lateral limit,
`0.50 rad/s` angular limit, and a `0.5 s` command watchdog. Override them
only after testing with the robot secured:

```bash
ros2 run go2_cmd_vel_bridge cmd_vel_bridge --ros-args \
  -p max_lateral_velocity:=0.20
```
