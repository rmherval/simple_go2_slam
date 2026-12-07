"""One clock offset for every /utlidar relay.

The Go2's internal board stamps /utlidar/* with its own clock, which is not
synced to the PC (it was 3657 s behind one week and 3998 s the next). The
clock_offset node measures offset = PC time - robot stamp from
/utlidar/robot_odom and publishes it on /utlidar_time_offset (latched).
Every relay applies that same value, so the cloud, odometry, IMU and TF stay
consistent with each other.

Network delay only makes (PC now - stamp) larger, so the smallest sample in
a window is the best estimate. The estimate is refreshed every window and
republished only when it moves by more than update_threshold, so a slowly
drifting robot clock is followed without jitter in the stamps.
"""

import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data,
)
from std_msgs.msg import Float64

OFFSET_TOPIC = '/utlidar_time_offset'


def offset_qos():
    return QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )


def stamp_to_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def ns_to_stamp(ns, stamp_type):
    stamp = stamp_type()
    stamp.sec = ns // 1_000_000_000
    stamp.nanosec = ns % 1_000_000_000
    return stamp


class SharedTimeOffset:
    """Subscriber side, used inside each relay node."""

    def __init__(self, node):
        self.node = node
        self.offset_ns = None
        node.create_subscription(
            Float64, OFFSET_TOPIC, self._callback, offset_qos()
        )

    def _callback(self, msg):
        if not math.isfinite(msg.data):
            return
        self.offset_ns = int(round(msg.data * 1e9))

    @property
    def ready(self):
        if self.offset_ns is None:
            self.node.get_logger().info(
                f'Waiting for {OFFSET_TOPIC} (clock_offset node)...',
                throttle_duration_sec=5.0,
            )
            return False
        return True

    def correct(self, stamp):
        """Robot stamp -> PC time, same message type as the input."""
        return ns_to_stamp(stamp_to_ns(stamp) + self.offset_ns, type(stamp))


class ClockOffset(Node):
    """Publisher side: measures the robot-to-PC clock offset."""

    def __init__(self):
        super().__init__('clock_offset')
        self.declare_parameter('mode', 'auto')
        self.declare_parameter('fixed_offset_seconds', 0.0)
        self.declare_parameter('window_size', 50)
        self.declare_parameter('update_threshold', 0.02)
        self.mode = str(self.get_parameter('mode').value)
        self.window_size = max(
            5, int(self.get_parameter('window_size').value)
        )
        self.threshold_ns = int(
            float(self.get_parameter('update_threshold').value) * 1e9
        )
        self.publisher = self.create_publisher(
            Float64, OFFSET_TOPIC, offset_qos()
        )
        self.published_ns = None
        self.window = []

        if self.mode == 'fixed':
            value = float(self.get_parameter('fixed_offset_seconds').value)
            self.publish(int(round(value * 1e9)))
            return
        if self.mode != 'auto':
            raise ValueError("mode must be 'auto' or 'fixed'")
        self.create_subscription(
            Odometry, '/utlidar/robot_odom', self.callback,
            qos_profile_sensor_data,
        )
        self.get_logger().info(
            'Measuring the robot clock offset from /utlidar/robot_odom...'
        )

    def callback(self, msg):
        stamp_ns = stamp_to_ns(msg.header.stamp)
        if stamp_ns <= 0:
            return
        self.window.append(self.get_clock().now().nanoseconds - stamp_ns)
        if len(self.window) < self.window_size:
            return
        estimate = min(self.window)
        self.window = []
        if (self.published_ns is None
                or abs(estimate - self.published_ns) > self.threshold_ns):
            self.publish(estimate)

    def publish(self, offset_ns):
        first = self.published_ns is None
        self.published_ns = offset_ns
        self.publisher.publish(Float64(data=offset_ns / 1e9))
        log = self.get_logger().info if first else self.get_logger().warning
        log(
            f'Robot clock offset {"set to" if first else "updated to"} '
            f'{offset_ns / 1e9:.3f} s (PC time - robot stamp).'
        )


def main(args=None):
    rclpy.init(args=args)
    node = ClockOffset()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
