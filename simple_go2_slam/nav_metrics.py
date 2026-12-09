"""Log one CSV row of navigation metrics per Nav2 goal.

Start it with the robot on the start cross, send the goal, and Ctrl+C it
after the run (or leave it running for several goals):

  ros2 run simple_go2_slam nav_metrics --ros-args -p scenario:=free

The controller label is read from ~/.ros/nav2_controller, which
navigation.launch.py writes; -p controller:=rpp overrides it. The goal pose
comes from /goal_pose (RViz "2D Goal Pose" or ros2 topic pub), or else from
the end of the first /plan.

Columns (one row per goal, appended to csv_file):
  run_id, timestamp, controller, scenario, goal_x, goal_y, goal_yaw,
  result (succeeded / aborted / canceled / preempted), success (1/0), time_s,
  path_walked_m (from /odom_local, so AMCL jumps don't count),
  plan_length_m (first /plan after the goal), path_ratio (walked / plan),
  final_xy_error_m, final_yaw_error_deg (map -> base_link vs the goal),
  recoveries (Nav2 number_of_recoveries), amcl_xy_std_mean_m,
  amcl_xy_std_max_m, amcl_yaw_std_mean_deg, amcl_yaw_std_max_deg.

It also saves the walked trajectory and the first plan of every run in
<csv folder>/paths/ for path plots (scripts/plot_nav_metrics.py).
"""

import csv
import math
import os
from datetime import datetime

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, Path
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

COLUMNS = [
    'run_id', 'timestamp', 'controller', 'scenario',
    'goal_x', 'goal_y', 'goal_yaw',
    'result', 'success', 'time_s',
    'path_walked_m', 'plan_length_m', 'path_ratio',
    'final_xy_error_m', 'final_yaw_error_deg', 'recoveries',
    'amcl_xy_std_mean_m', 'amcl_xy_std_max_m',
    'amcl_yaw_std_mean_deg', 'amcl_yaw_std_max_deg',
]
TERMINAL = {
    GoalStatus.STATUS_SUCCEEDED: 'succeeded',
    GoalStatus.STATUS_ABORTED: 'aborted',
    GoalStatus.STATUS_CANCELED: 'canceled',
}


def yaw_of(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    )


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def path_length(points):
    return sum(
        math.hypot(b[0] - a[0], b[1] - a[1])
        for a, b in zip(points, points[1:])
    )


class Run:
    def __init__(self, goal_id, goal, start):
        self.goal_id = goal_id
        self.goal = goal  # (x, y, yaw) in map, or None if unknown
        self.start = start
        self.plan = None  # [(x, y), ...] of the first plan
        self.walked = 0.0
        self.last_odom = None
        self.trajectory = []  # [(t, x, y), ...] in map from feedback
        self.recoveries = 0
        self.amcl_xy = []
        self.amcl_yaw = []


class NavMetrics(Node):
    def __init__(self):
        super().__init__('nav_metrics')
        self.declare_parameter('controller', '')
        self.declare_parameter('scenario', 'free')
        self.declare_parameter(
            'csv_file',
            os.path.expanduser('~/ros2_ws/nav_results/runs.csv'),
        )
        self.declare_parameter('odom_topic', '/odom_local')
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        # Ignore odometry steps smaller than this (standing-still jitter).
        self.declare_parameter('min_step', 0.005)

        self.csv_file = os.path.expanduser(
            str(self.get_parameter('csv_file').value)
        )
        self.paths_dir = os.path.join(
            os.path.dirname(self.csv_file) or '.', 'paths'
        )
        os.makedirs(self.paths_dir, exist_ok=True)
        self.min_step = float(self.get_parameter('min_step').value)
        self.global_frame = str(self.get_parameter('global_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.controller = str(self.get_parameter('controller').value)
        if not self.controller:
            try:
                with open(os.path.expanduser('~/.ros/nav2_controller')) as f:
                    self.controller = f.read().strip()
            except OSError:
                pass
        self.controller = self.controller or 'unknown'
        self.scenario = str(self.get_parameter('scenario').value)

        self.run = None
        self.finished_ids = set()
        self.last_goal = None
        self.last_goal_time = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            GoalStatusArray, '/navigate_to_pose/_action/status',
            self.status_callback, latched,
        )
        self.create_subscription(
            NavigateToPose.Impl.FeedbackMessage,
            '/navigate_to_pose/_action/feedback',
            self.feedback_callback, 10,
        )
        self.create_subscription(
            PoseStamped, '/goal_pose', self.goal_callback, 10
        )
        self.create_subscription(Path, '/plan', self.plan_callback, 10)
        self.create_subscription(
            Odometry, str(self.get_parameter('odom_topic').value),
            self.odom_callback, qos_profile_sensor_data,
        )
        self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self.amcl_callback,
            latched,
        )

        self.get_logger().info(
            f"Logging controller '{self.controller}', scenario "
            f"'{self.scenario}' to {self.csv_file}. Send a goal."
        )

    # ---- inputs -------------------------------------------------------------
    def goal_callback(self, msg: PoseStamped):
        p = msg.pose
        self.last_goal = (p.position.x, p.position.y, yaw_of(p.orientation))
        self.last_goal_time = self.get_clock().now()

    def status_callback(self, msg: GoalStatusArray):
        for status in msg.status_list:
            goal_id = bytes(status.goal_info.goal_id.uuid)
            if goal_id in self.finished_ids:
                continue
            active = status.status in (
                GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING
            )
            if active and (self.run is None or self.run.goal_id != goal_id):
                if self.run is not None:
                    # A new goal pre-empted the running one.
                    self.finish('preempted')
                self.start_run(goal_id)
            elif (status.status in TERMINAL and self.run is not None
                  and self.run.goal_id == goal_id):
                self.finish(TERMINAL[status.status])

    def start_run(self, goal_id):
        now = self.get_clock().now()
        goal = None
        if (self.last_goal is not None
                and now - self.last_goal_time < Duration(seconds=5.0)):
            goal = self.last_goal
        self.run = Run(goal_id, goal, now)
        if goal is None:
            # Not sent on /goal_pose (e.g. ros2 action send_goal): the goal
            # is taken from the end of the first /plan.
            self.get_logger().info('Run started, waiting for the plan.')
        else:
            self.announce_run()

    def announce_run(self):
        goal = tuple(round(v, 3) for v in self.run.goal)
        self.get_logger().info(f'Run started, goal={goal}')

    def plan_callback(self, msg: Path):
        if self.run is not None and self.run.plan is None and msg.poses:
            self.run.plan = [
                (p.pose.position.x, p.pose.position.y) for p in msg.poses
            ]
            if self.run.goal is None:
                last = msg.poses[-1].pose
                self.run.goal = (last.position.x, last.position.y,
                                 yaw_of(last.orientation))
                self.announce_run()

    def odom_callback(self, msg: Odometry):
        if self.run is None:
            return
        pos = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        if self.run.last_odom is None:
            self.run.last_odom = pos
            return
        step = math.hypot(
            pos[0] - self.run.last_odom[0], pos[1] - self.run.last_odom[1]
        )
        if step >= self.min_step:
            self.run.walked += step
            self.run.last_odom = pos

    def feedback_callback(self, msg):
        if self.run is None or bytes(msg.goal_id.uuid) != self.run.goal_id:
            return
        fb = msg.feedback
        self.run.recoveries = max(
            self.run.recoveries, int(fb.number_of_recoveries)
        )
        t = (self.get_clock().now() - self.run.start).nanoseconds * 1e-9
        p = fb.current_pose.pose.position
        traj = self.run.trajectory
        if not traj or t - traj[-1][0] >= 0.2:
            traj.append((t, p.x, p.y))

    def amcl_callback(self, msg: PoseWithCovarianceStamped):
        if self.run is None:
            return
        cov = msg.pose.covariance
        self.run.amcl_xy.append(math.sqrt(max(cov[0] + cov[7], 0.0)))
        self.run.amcl_yaw.append(math.degrees(math.sqrt(max(cov[35], 0.0))))

    # ---- output -------------------------------------------------------------
    def robot_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                self.global_frame, self.base_frame, Time()
            )
        except TransformException as exc:
            self.get_logger().warn(f'No {self.global_frame} pose: {exc}')
            return None
        t = tf.transform
        return (t.translation.x, t.translation.y, yaw_of(t.rotation))

    def finish(self, result):
        run = self.run
        self.run = None
        self.finished_ids.add(run.goal_id)
        elapsed = (self.get_clock().now() - run.start).nanoseconds * 1e-9

        xy_err = yaw_err = ''
        pose = self.robot_pose()
        if pose is not None and run.goal is not None:
            xy_err = math.hypot(pose[0] - run.goal[0], pose[1] - run.goal[1])
            yaw_err = abs(math.degrees(wrap(pose[2] - run.goal[2])))
        plan_len = path_length(run.plan) if run.plan else ''
        ratio = run.walked / plan_len if plan_len else ''

        def stats(values):
            if not values:
                return '', ''
            return sum(values) / len(values), max(values)

        xy_mean, xy_max = stats(run.amcl_xy)
        yaw_mean, yaw_max = stats(run.amcl_yaw)
        run_id = self.next_run_id()
        controller = self.controller
        scenario = self.scenario
        goal = run.goal or ('', '', '')
        row = {
            'run_id': run_id,
            'timestamp': datetime.now().isoformat(timespec='seconds'),
            'controller': controller,
            'scenario': scenario,
            'goal_x': goal[0], 'goal_y': goal[1], 'goal_yaw': goal[2],
            'result': result,
            'success': int(result == 'succeeded'),
            'time_s': elapsed,
            'path_walked_m': run.walked,
            'plan_length_m': plan_len,
            'path_ratio': ratio,
            'final_xy_error_m': xy_err,
            'final_yaw_error_deg': yaw_err,
            'recoveries': run.recoveries,
            'amcl_xy_std_mean_m': xy_mean,
            'amcl_xy_std_max_m': xy_max,
            'amcl_yaw_std_mean_deg': yaw_mean,
            'amcl_yaw_std_max_deg': yaw_max,
        }
        row = {k: round(v, 4) if isinstance(v, float) else v
               for k, v in row.items()}
        new_file = not os.path.exists(self.csv_file)
        with open(self.csv_file, 'a', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=COLUMNS)
            if new_file:
                writer.writeheader()
            writer.writerow(row)
        self.save_paths(run, run_id, controller, scenario)
        self.get_logger().info(
            f"Run {run_id}: {result}, {row['time_s']} s, walked "
            f"{row['path_walked_m']} m (plan {row['plan_length_m']} m), "
            f"error {row['final_xy_error_m']} m / "
            f"{row['final_yaw_error_deg']} deg, "
            f"recoveries {run.recoveries}"
        )

    def next_run_id(self):
        if not os.path.exists(self.csv_file):
            return 1
        with open(self.csv_file) as f:
            ids = [int(r['run_id']) for r in csv.DictReader(f)
                   if r.get('run_id', '').isdigit()]
        return max(ids, default=0) + 1

    def save_paths(self, run, run_id, controller, scenario):
        name = f'run_{run_id:03d}_{controller}_{scenario}'
        with open(os.path.join(self.paths_dir, name + '_walked.csv'),
                  'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['t', 'x', 'y'])
            writer.writerows(
                (round(t, 2), round(x, 3), round(y, 3))
                for t, x, y in run.trajectory
            )
        if run.plan:
            with open(os.path.join(self.paths_dir, name + '_plan.csv'),
                      'w', newline='') as f:
                writer = csv.writer(f)
                writer.writerow(['x', 'y'])
                writer.writerows(
                    (round(x, 3), round(y, 3)) for x, y in run.plan
                )


def main(args=None):
    rclpy.init(args=args)
    node = NavMetrics()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
