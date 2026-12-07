"""Keep the 2D Goal Pose visible in RViz until Nav2 reaches it.

Listens to /goal_pose (the RViz "2D Goal Pose" tool) and draws a green arrow
there on /goal_marker. The arrow is removed when the navigate_to_pose action
reports that goal as SUCCEEDED. If navigation fails or is cancelled, the
arrow stays (turned orange) so you can see where the robot was meant to go.
"""

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from visualization_msgs.msg import Marker

GREEN = (0.1, 0.85, 0.2)
ORANGE = (1.0, 0.55, 0.0)


class GoalMarker(Node):
    def __init__(self):
        super().__init__('goal_marker')
        self.declare_parameter(
            'status_topic', '/navigate_to_pose/_action/status'
        )
        self.goal = None
        self.goal_time = None
        self.color = GREEN
        self.publisher = self.create_publisher(Marker, '/goal_marker', 10)
        self.create_subscription(
            PoseStamped, '/goal_pose', self.goal_callback, 10
        )
        # Action status topics are latched (transient local).
        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            GoalStatusArray,
            str(self.get_parameter('status_topic').value),
            self.status_callback,
            status_qos,
        )
        # Republish so RViz shows it even if it starts after the goal.
        self.create_timer(1.0, self.publish_marker)

    def goal_callback(self, msg: PoseStamped):
        self.goal = msg
        # bt_navigator accepts the goal after this; allow 1 s of slack.
        self.goal_time = self.get_clock().now() - Duration(seconds=1.0)
        self.color = GREEN
        self.publish_marker()

    def status_callback(self, msg: GoalStatusArray):
        if self.goal is None:
            return
        # The newest goal accepted after our /goal_pose decides the state.
        newest = None
        for status in msg.status_list:
            accepted = Time.from_msg(status.goal_info.stamp)
            if accepted < self.goal_time:
                continue
            if newest is None or accepted >= Time.from_msg(
                newest.goal_info.stamp
            ):
                newest = status
        if newest is None:
            return
        if newest.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('Goal reached; removing goal marker.')
            self.goal = None
            self.delete_marker()
        elif newest.status in (
            GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED
        ):
            self.color = ORANGE
            self.publish_marker()

    def publish_marker(self):
        if self.goal is None:
            return
        marker = Marker()
        marker.header.frame_id = self.goal.header.frame_id or 'map'
        marker.header.stamp = Time().to_msg()  # latest available TF
        marker.ns = 'goal'
        marker.id = 0
        marker.type = Marker.ARROW
        marker.action = Marker.ADD
        marker.pose = self.goal.pose
        marker.scale.x = 0.45
        marker.scale.y = 0.08
        marker.scale.z = 0.08
        marker.color.r, marker.color.g, marker.color.b = self.color
        marker.color.a = 1.0
        self.publisher.publish(marker)

    def delete_marker(self):
        marker = Marker()
        marker.header.frame_id = 'map'
        marker.ns = 'goal'
        marker.id = 0
        marker.action = Marker.DELETE
        self.publisher.publish(marker)


def main(args=None):
    rclpy.init(args=args)
    node = GoalMarker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
