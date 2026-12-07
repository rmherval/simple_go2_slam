import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from simple_go2_slam.time_offset import SharedTimeOffset


class ImuRelay(Node):
    def __init__(self):
        super().__init__('imu_relay')
        self.declare_parameter('angular_velocity_z_stddev', 0.10)
        self.declare_parameter('target_frame', 'base_link')
        self.time_offset = SharedTimeOffset(self)
        self.angular_velocity_z_variance = float(
            self.get_parameter('angular_velocity_z_stddev').value
        ) ** 2
        self.target_frame = str(
            self.get_parameter('target_frame').value
        )
        source_qos = QoSProfile(depth=10)
        source_qos.reliability = ReliabilityPolicy.RELIABLE
        self.publisher = self.create_publisher(
            Imu, '/imu_local', source_qos
        )
        self.subscription = self.create_subscription(
            Imu, '/utlidar/imu', self.callback, source_qos
        )

    def callback(self, msg: Imu):
        if not self.time_offset.ready:
            return
        corrected = Imu()
        corrected.header = msg.header
        corrected.header.frame_id = self.target_frame
        corrected.header.stamp = self.time_offset.correct(msg.header.stamp)
        corrected.angular_velocity = msg.angular_velocity
        corrected.angular_velocity_covariance[8] = (
            self.angular_velocity_z_variance
        )
        corrected.orientation_covariance[0] = -1.0
        corrected.linear_acceleration_covariance[0] = -1.0
        self.publisher.publish(corrected)


def main(args=None):
    rclpy.init(args=args)
    node = ImuRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
