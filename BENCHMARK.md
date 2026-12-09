# Controller benchmark

Build once after changes (in the container):

    apt install -y ros-humble-nav2-mppi-controller   # only once, for MPPI
    cd /root/ros2_ws && colcon build --packages-select simple_go2_slam && source install/setup.bash

## 1. Launch navigation with a controller (dwb, rpp or mppi)

    ros2 launch simple_go2_slam navigation.launch.py map:=/root/ros2_ws/src/simple_go2_slam/maps/lab_map_v3.yaml controller:=rpp

Set the initial pose with "2D Pose Estimate" in RViz.
Optional: `max_vel:=0.3` (default 0.20 m/s for every controller).

## 2. Save the data (robot on the start cross)

    ros2 run simple_go2_slam nav_metrics --ros-args -p scenario:=free

Use `scenario:=obstacle` for the runs with the obstacle. The controller name
is picked up from the launch. Every goal Nav2 receives while it runs becomes
one row in /root/ros2_ws/nav_results/runs.csv (+ its path in nav_results/paths/).
Ctrl+C it after the run, before walking the robot back to the start.

## 3. Send the goal

    ros2 topic pub --once -w 3 /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: map}, pose: {position: {x: -4.23009, y: 2.15017, z: 0.0}, orientation: {z: 0.672955, w: 0.739683}}}"

`-w 3` waits until Nav2, the goal arrow and the logger are listening, so the
goal is never lost. (RViz "2D Goal Pose" also works.)

To go back to the start (with the logger stopped):

    ros2 topic pub --once -w 2 /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: map}, pose: {position: {x: -0.16486, y: 0.35145, z: 0.0}, orientation: {z: 0.999796, w: 0.020195}}}"

## Results

    pip install matplotlib   # only once
    python3 src/simple_go2_slam/scripts/plot_nav_metrics.py /root/ros2_ws/nav_results/runs.csv

Writes summary.md (table for the report), summary.csv, metrics.png and
paths_<scenario>.png next to the CSV.
