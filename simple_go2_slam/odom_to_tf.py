import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from rclpy.qos import qos_profile_sensor_data

class OdomToTf(Node):
    def __init__(self):
        super().__init__('odom_to_tf_custom')
        self.declare_parameter('time_offset_seconds', 0.0)
        self.time_offset = float(
            self.get_parameter('time_offset_seconds').value
        )
        self.tf_broadcaster = TransformBroadcaster(self)
        self.sub = self.create_subscription(
            Odometry,
            '/utlidar/robot_odom',
            self.odom_callback,
            qos_profile_sensor_data
        )
        self.get_logger().info(
            'Publicador odom -> base_link activo desde /utlidar/robot_odom '
            f'(offset {self.time_offset:.3f} s).'
        )

    def odom_callback(self, msg: Odometry):
        t = TransformStamped()
        offset = rclpy.time.Duration(seconds=self.time_offset)
        t.header.stamp = (
            rclpy.time.Time.from_msg(msg.header.stamp) + offset
        ).to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'

        # 2D like the EKF (two_d_mode): x, y and yaw only. A full 3D pose
        # tilts the scan with the body and shifts it in height.
        q = msg.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )
        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.translation.z = 0.0
        t.transform.rotation.z = math.sin(yaw / 2.0)
        t.transform.rotation.w = math.cos(yaw / 2.0)

        self.tf_broadcaster.sendTransform(t)

def main(args=None):
    rclpy.init(args=args)
    node = OdomToTf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()